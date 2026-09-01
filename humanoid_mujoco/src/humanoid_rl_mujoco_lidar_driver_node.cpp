/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file humanoid_rl_mujoco_lidar_driver_node.cpp
 * @brief LingLong MuJoCo driver with same-instance lidar and RGBD publishers.
 */

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "mujoco_sim.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_base.h"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "transport_executor.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Rpy {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

double DegToRad(double deg) {
    return deg * kPi / 180.0;
}

builtin_interfaces::msg::Time ToRosTime(double seconds) {
    builtin_interfaces::msg::Time stamp;
    if (seconds < 0.0) {
        seconds = 0.0;
    }
    stamp.sec = static_cast<int32_t>(std::floor(seconds));
    stamp.nanosec = static_cast<uint32_t>((seconds - stamp.sec) * 1e9);
    return stamp;
}

Quaternion Normalize(Quaternion q) {
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm <= 0.0) {
        return {};
    }
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    return q;
}

Rpy QuatToRpy(const Quaternion &q_in) {
    const auto q = Normalize(q_in);
    Rpy rpy;

    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    rpy.roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    rpy.pitch = std::abs(sinp) >= 1.0 ? std::copysign(kPi / 2.0, sinp) : std::asin(sinp);

    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    rpy.yaw = std::atan2(siny_cosp, cosy_cosp);
    return rpy;
}

Quaternion RpyToQuat(double roll, double pitch, double yaw) {
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);

    Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return Normalize(q);
}

void AssignQuaternion(geometry_msgs::msg::Quaternion *dst, const Quaternion &src) {
    dst->w = src.w;
    dst->x = src.x;
    dst->y = src.y;
    dst->z = src.z;
}

robot_base::RobotData ToRobotData(const mujoco_sim::SimState &sim_state) {
    robot_base::RobotData state;
    state.num_dof = sim_state.num_dof;
    state.joint_pos = sim_state.joint_pos;
    state.joint_vel = sim_state.joint_vel;
    state.base_pos = sim_state.base_pos;
    state.base_quat = sim_state.base_quat;
    state.base_vel = sim_state.base_vel;
    state.gyro = sim_state.gyro;
    state.rpy = sim_state.rpy;
    state.time = sim_state.time;
    return state;
}

mujoco_sim::SimControl ToSimControl(const robot_base::ControlCmd &command) {
    if (command.actuation_mode != robot_base::ActuationMode::HYBRID &&
        command.actuation_mode != robot_base::ActuationMode::POSITION) {
        throw std::runtime_error(
            "mujoco sensor driver supports only HYBRID and POSITION actuation modes");
    }
    if (command.actuation_mode == robot_base::ActuationMode::HYBRID) {
        for (double torque : command.target_torque) {
            if (torque != 0.0) {
                throw std::runtime_error(
                    "mujoco sensor driver does not support feed-forward torque");
            }
        }
    }

    mujoco_sim::SimControl control;
    control.enable = command.enable;
    control.target_pos = command.target_pos;
    control.target_vel = command.target_vel;
    control.kp = command.kp;
    control.kd = command.kd;
    return control;
}

}  // namespace

class LinglongRlMujocoLidarDriver final : public rclcpp::Node {
public:
    explicit LinglongRlMujocoLidarDriver(const rclcpp::NodeOptions &options)
        : Node("humanoid_rl_mujoco_lidar_driver", options) {
        robot_config_path_ = declare_parameter<std::string>("robot_config_path", "");
        if (robot_config_path_.empty()) {
            throw std::runtime_error("robot_config_path is required");
        }

        sensor_mode_ = declare_parameter<std::string>("sensor_mode", "lidar");
        if (sensor_mode_ != "lidar" && sensor_mode_ != "rgbd" && sensor_mode_ != "both") {
            throw std::runtime_error("sensor_mode must be lidar, rgbd or both");
        }
        publish_lidar_ = sensor_mode_ == "lidar" || sensor_mode_ == "both";
        publish_rgbd_ = sensor_mode_ == "rgbd" || sensor_mode_ == "both";
        scene_xml_override_ = declare_parameter<std::string>("scene_xml", "");

        points_topic_ = declare_parameter<std::string>("points_topic", "/points");
        odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        base_footprint_frame_ =
            declare_parameter<std::string>("base_footprint_frame", "base_footprint");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        lidar_frame_ = declare_parameter<std::string>("lidar_frame", "lidar3d_link");
        lidar_site_name_ = declare_parameter<std::string>("lidar_site_name", "lidar3d_site");
        publish_clock_ = declare_parameter<bool>("publish_clock", true);
        publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 10.0);
        horizontal_samples_ = declare_parameter<int>("horizontal_samples", 720);
        vertical_samples_ = declare_parameter<int>("vertical_samples", 16);
        horizontal_fov_rad_ = DegToRad(declare_parameter<double>("horizontal_fov_deg", 360.0));
        vertical_fov_rad_ = DegToRad(declare_parameter<double>("vertical_fov_deg", 30.0));
        min_range_ = declare_parameter<double>("min_range", 0.12);
        max_range_ = declare_parameter<double>("max_range", 12.0);

        camera_name_ = declare_parameter<std::string>("camera_name", "rgbd_camera");
        camera_optical_frame_ =
            declare_parameter<std::string>("camera_optical_frame", "camera_rgb_optical_frame");
        rgb_topic_ = declare_parameter<std::string>("rgb_topic", "/camera/image_raw");
        depth_topic_ =
            declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
        camera_info_topic_ =
            declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
        camera_width_ = declare_parameter<int>("camera_width", 320);
        camera_height_ = declare_parameter<int>("camera_height", 240);
        camera_fov_rad_ = DegToRad(declare_parameter<double>("camera_fov_deg", 60.0));
        camera_min_range_ = declare_parameter<double>("camera_min_range", 0.1);
        camera_max_range_ = declare_parameter<double>("camera_max_range", 8.0);
        camera_rate_hz_ = declare_parameter<double>("camera_rate_hz", 10.0);

        if (publish_rate_hz_ <= 0.0 || horizontal_samples_ <= 0 || vertical_samples_ <= 0 ||
            camera_width_ <= 0 || camera_height_ <= 0 || camera_rate_hz_ <= 0.0) {
            throw std::runtime_error("publish_rate_hz and lidar sample counts must be positive");
        }

        if (publish_lidar_) {
            points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                points_topic_, rclcpp::SensorDataQoS());
        }
        if (publish_rgbd_) {
            rgb_pub_ = create_publisher<sensor_msgs::msg::Image>(rgb_topic_, 10);
            depth_pub_ = create_publisher<sensor_msgs::msg::Image>(depth_topic_, 10);
            camera_info_pub_ =
                create_publisher<sensor_msgs::msg::CameraInfo>(camera_info_topic_, 10);
        }
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
        clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        LoadRobotConfig();

        transport_ = transport::Create(robot_config_path_);
        if (!transport_->Init(robot_config_path_, transport::Role::DRIVER)) {
            throw std::runtime_error("failed to initialize driver transport");
        }

        simulator_ = std::make_unique<mujoco_sim::Simulator>(robot_config_path_, robot_name_,
            num_dof_, scene_xml_path_, default_joint_pos_, kp_, kd_, true);
        simulator_->SetObserveCallback(
            [this](const mujoco_sim::SimState &state, const mujoco_sim::ObserveFrame &frame) {
                PublishRosFrame(state, frame);
            });

        RCLCPP_INFO(get_logger(), "LingLong same-instance MuJoCo sensor driver ready: mode=%s scene=%s",
            sensor_mode_.c_str(), scene_xml_path_.c_str());
    }

    void Run() {
        auto last_mode = robot_base::ControlMode::POWER_OFF;
        simulator_->Run(
            [&](const mujoco_sim::SimState &sim_state) -> std::optional<mujoco_sim::SimControl> {
                transport_->SendState(ToRobotData(sim_state));
                robot_base::ControlCmd latest;
                robot_base::ControlCmd received;
                bool has_command = false;
                while (transport_->RecvControl(received)) {
                    latest = std::move(received);
                    has_command = true;
                }
                if (!has_command) {
                    return std::nullopt;
                }

                if (latest.mode != last_mode) {
                    if (latest.mode == robot_base::ControlMode::RL) {
                        simulator_->SetAssistEnabled(false);
                    } else if (latest.mode == robot_base::ControlMode::POWER_OFF) {
                        simulator_->SetAssistEnabled(true);
                    }
                    last_mode = latest.mode;
                }
                return ToSimControl(latest);
            },
            []() { return rclcpp::ok(); });
    }

private:
    void LoadRobotConfig() {
        const auto yaml_file = robot_base::YamlFile::Load(robot_config_path_);
        robot_name_ = yaml_file.Read<std::string>("robot_base.name").value();
        num_dof_ = yaml_file.Read<int>("robot_base.num_dof").value();
        const std::string robot_dir =
            yaml_file.ToAbsPath(yaml_file.Read<std::string>("robot_base.robot_dir").value());
        const std::string scene = scene_xml_override_.empty()
            ? yaml_file.Read<std::string>("simulation.mujoco.scene_xml").value_or("scene_lidar.xml")
            : scene_xml_override_;
        scene_xml_path_ = !scene.empty() && scene.front() == '/'
            ? scene
            : robot_dir + "/resources/xml/" + scene;
        default_joint_pos_ =
            yaml_file.Read<std::vector<double>>("robot_base.default_joint_pos").value();
        kp_ = yaml_file.Read<std::vector<double>>("robot_base.kp").value_or(std::vector<double>{});
        kd_ = yaml_file.Read<std::vector<double>>("robot_base.kd").value_or(std::vector<double>{});
    }

    void PublishRosFrame(const mujoco_sim::SimState &state,
        const mujoco_sim::ObserveFrame &frame) {
        const double period = 1.0 / publish_rate_hz_;
        const auto stamp = ToRosTime(state.time);
        if (last_publish_time_ < 0.0 || state.time - last_publish_time_ >= period) {
            last_publish_time_ = state.time;
            if (publish_clock_) {
                rosgraph_msgs::msg::Clock clock;
                clock.clock = stamp;
                clock_pub_->publish(clock);
            }

            PublishOdometryAndTf(state, frame, stamp);
            if (publish_lidar_) {
                PublishPointCloud(state, frame, stamp);
            }
        }

        const double camera_period = 1.0 / camera_rate_hz_;
        if (publish_rgbd_ &&
            (last_camera_publish_time_ < 0.0 ||
                state.time - last_camera_publish_time_ >= camera_period)) {
            last_camera_publish_time_ = state.time;
            PublishRgbd(frame, stamp);
        }
    }

    void PublishOdometryAndTf(const mujoco_sim::SimState &state,
        const mujoco_sim::ObserveFrame &frame,
        const builtin_interfaces::msg::Time &stamp) {
        const Quaternion base_q{state.base_quat[0], state.base_quat[1], state.base_quat[2],
            state.base_quat[3]};
        const Rpy rpy = QuatToRpy(base_q);
        const Quaternion yaw_q = RpyToQuat(0.0, 0.0, rpy.yaw);
        const Quaternion roll_pitch_q = RpyToQuat(rpy.roll, rpy.pitch, 0.0);

        geometry_msgs::msg::TransformStamped odom_tf;
        odom_tf.header.stamp = stamp;
        odom_tf.header.frame_id = odom_frame_;
        odom_tf.child_frame_id = base_footprint_frame_;
        odom_tf.transform.translation.x = state.base_pos[0];
        odom_tf.transform.translation.y = state.base_pos[1];
        odom_tf.transform.translation.z = 0.0;
        AssignQuaternion(&odom_tf.transform.rotation, yaw_q);

        geometry_msgs::msg::TransformStamped base_tf;
        base_tf.header.stamp = stamp;
        base_tf.header.frame_id = base_footprint_frame_;
        base_tf.child_frame_id = base_frame_;
        base_tf.transform.translation.z = state.base_pos[2];
        AssignQuaternion(&base_tf.transform.rotation, roll_pitch_q);

        tf_broadcaster_->sendTransform(odom_tf);
        tf_broadcaster_->sendTransform(base_tf);

        const auto *model = static_cast<const mjModel *>(frame.model);
        const auto *data = static_cast<const mjData *>(frame.data);
        const int site_id = model ? mj_name2id(const_cast<mjModel *>(model), mjOBJ_SITE,
            lidar_site_name_.c_str()) : -1;
        if (data && site_id >= 0 && frame.base_body_id >= 0) {
            const double *base_pos = data->xpos + 3 * frame.base_body_id;
            const double *base_mat = data->xmat + 9 * frame.base_body_id;
            const double *site_pos = data->site_xpos + 3 * site_id;
            const double *site_mat = data->site_xmat + 9 * site_id;

            mjtNum relative_pos[3] = {};
            mjtNum relative_mat[9] = {};
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {
                    relative_mat[3 * row + col] =
                        base_mat[row] * site_mat[col] +
                        base_mat[3 + row] * site_mat[3 + col] +
                        base_mat[6 + row] * site_mat[6 + col];
                }
                relative_pos[row] =
                    base_mat[row] * (site_pos[0] - base_pos[0]) +
                    base_mat[3 + row] * (site_pos[1] - base_pos[1]) +
                    base_mat[6 + row] * (site_pos[2] - base_pos[2]);
            }
            mjtNum relative_quat[4] = {};
            mju_mat2Quat(relative_quat, relative_mat);

            geometry_msgs::msg::TransformStamped lidar_tf;
            lidar_tf.header.stamp = stamp;
            lidar_tf.header.frame_id = base_frame_;
            lidar_tf.child_frame_id = lidar_frame_;
            lidar_tf.transform.translation.x = relative_pos[0];
            lidar_tf.transform.translation.y = relative_pos[1];
            lidar_tf.transform.translation.z = relative_pos[2];
            AssignQuaternion(&lidar_tf.transform.rotation,
                {relative_quat[0], relative_quat[1], relative_quat[2], relative_quat[3]});
            tf_broadcaster_->sendTransform(lidar_tf);
        }

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_footprint_frame_;
        odom.pose.pose.position.x = state.base_pos[0];
        odom.pose.pose.position.y = state.base_pos[1];
        odom.pose.pose.position.z = 0.0;
        AssignQuaternion(&odom.pose.pose.orientation, yaw_q);
        odom.twist.twist.linear.x = state.base_vel[0];
        odom.twist.twist.linear.y = state.base_vel[1];
        odom.twist.twist.angular.z = state.base_vel[5];
        odom_pub_->publish(odom);
    }

    void PublishPointCloud(const mujoco_sim::SimState &,
        const mujoco_sim::ObserveFrame &frame,
        const builtin_interfaces::msg::Time &stamp) {
        const auto *model = static_cast<const mjModel *>(frame.model);
        const auto *data = static_cast<const mjData *>(frame.data);
        if (!model || !data) {
            return;
        }

        const int site_id = mj_name2id(const_cast<mjModel *>(model), mjOBJ_SITE,
            lidar_site_name_.c_str());
        if (site_id < 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "MuJoCo site '%s' not found; skipping lidar cloud", lidar_site_name_.c_str());
            return;
        }

        const double *origin = data->site_xpos + 3 * site_id;
        const double *site_xmat = data->site_xmat + 9 * site_id;
        mjtByte geomgroup[6] = {1, 0, 0, 0, 0, 0};

        std::vector<float> points;
        points.reserve(static_cast<size_t>(horizontal_samples_ * vertical_samples_ * 4));
        for (int v = 0; v < vertical_samples_; ++v) {
            const double v_ratio =
                vertical_samples_ == 1 ? 0.5 : static_cast<double>(v) / (vertical_samples_ - 1);
            const double v_angle = (v_ratio - 0.5) * vertical_fov_rad_;
            const double cv = std::cos(v_angle);
            const double sv = std::sin(v_angle);
            for (int h = 0; h < horizontal_samples_; ++h) {
                const double h_angle =
                    -0.5 * horizontal_fov_rad_ +
                    static_cast<double>(h) / horizontal_samples_ * horizontal_fov_rad_;
                const std::array<double, 3> dir_local = {
                    cv * std::cos(h_angle),
                    cv * std::sin(h_angle),
                    sv,
                };
                std::array<double, 3> dir_world = {
                    site_xmat[0] * dir_local[0] + site_xmat[1] * dir_local[1] +
                        site_xmat[2] * dir_local[2],
                    site_xmat[3] * dir_local[0] + site_xmat[4] * dir_local[1] +
                        site_xmat[5] * dir_local[2],
                    site_xmat[6] * dir_local[0] + site_xmat[7] * dir_local[1] +
                        site_xmat[8] * dir_local[2],
                };
                int geom_id = -1;
                const mjtNum distance = mj_ray(const_cast<mjModel *>(model),
                    const_cast<mjData *>(data), origin, dir_world.data(), geomgroup, 1,
                    frame.base_body_id, &geom_id);
                if (distance < min_range_ || distance > max_range_ || geom_id < 0) {
                    continue;
                }
                points.push_back(static_cast<float>(dir_local[0] * distance));
                points.push_back(static_cast<float>(dir_local[1] * distance));
                points.push_back(static_cast<float>(dir_local[2] * distance));
                points.push_back(1.0f);
            }
        }

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp = stamp;
        cloud.header.frame_id = lidar_frame_;
        cloud.height = 1;
        cloud.width = static_cast<uint32_t>(points.size() / 4);
        cloud.is_bigendian = false;
        cloud.is_dense = true;
        cloud.point_step = 16;
        cloud.row_step = cloud.point_step * cloud.width;
        cloud.fields.resize(4);
        const char *names[] = {"x", "y", "z", "intensity"};
        for (size_t i = 0; i < cloud.fields.size(); ++i) {
            cloud.fields[i].name = names[i];
            cloud.fields[i].offset = static_cast<uint32_t>(i * sizeof(float));
            cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            cloud.fields[i].count = 1;
        }
        cloud.data.resize(points.size() * sizeof(float));
        if (!points.empty()) {
            std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
        }
        points_pub_->publish(cloud);
    }

    void PublishCameraOpticalTf(const mujoco_sim::ObserveFrame &frame,
                                const builtin_interfaces::msg::Time &stamp,
                                int camera_id) {
        const auto *model = static_cast<const mjModel *>(frame.model);
        const auto *data = static_cast<const mjData *>(frame.data);
        if (!model || !data || camera_id < 0 || frame.base_body_id < 0) {
            return;
        }

        const double *base_pos = data->xpos + 3 * frame.base_body_id;
        const double *base_mat = data->xmat + 9 * frame.base_body_id;
        const double *camera_pos = data->cam_xpos + 3 * camera_id;
        const double *camera_mat = data->cam_xmat + 9 * camera_id;
        const mjtNum optical_mat[9] = {
            camera_mat[0], -camera_mat[1], -camera_mat[2],
            camera_mat[3], -camera_mat[4], -camera_mat[5],
            camera_mat[6], -camera_mat[7], -camera_mat[8],
        };

        mjtNum relative_pos[3] = {};
        mjtNum relative_mat[9] = {};
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                relative_mat[3 * row + col] =
                    base_mat[row] * optical_mat[col] +
                    base_mat[3 + row] * optical_mat[3 + col] +
                    base_mat[6 + row] * optical_mat[6 + col];
            }
            relative_pos[row] =
                base_mat[row] * (camera_pos[0] - base_pos[0]) +
                base_mat[3 + row] * (camera_pos[1] - base_pos[1]) +
                base_mat[6 + row] * (camera_pos[2] - base_pos[2]);
        }
        mjtNum relative_quat[4] = {};
        mju_mat2Quat(relative_quat, relative_mat);

        geometry_msgs::msg::TransformStamped camera_tf;
        camera_tf.header.stamp = stamp;
        camera_tf.header.frame_id = base_frame_;
        camera_tf.child_frame_id = camera_optical_frame_;
        camera_tf.transform.translation.x = relative_pos[0];
        camera_tf.transform.translation.y = relative_pos[1];
        camera_tf.transform.translation.z = relative_pos[2];
        AssignQuaternion(&camera_tf.transform.rotation,
            {relative_quat[0], relative_quat[1], relative_quat[2], relative_quat[3]});
        tf_broadcaster_->sendTransform(camera_tf);
    }

    void PublishRgbd(const mujoco_sim::ObserveFrame &frame,
        const builtin_interfaces::msg::Time &stamp) {
        const auto *model = static_cast<const mjModel *>(frame.model);
        const auto *data = static_cast<const mjData *>(frame.data);
        if (!model || !data) {
            return;
        }

        const int camera_id = mj_name2id(const_cast<mjModel *>(model), mjOBJ_CAMERA,
            camera_name_.c_str());
        if (camera_id < 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "MuJoCo camera '%s' not found; skipping RGBD images", camera_name_.c_str());
            return;
        }

        const double *origin = data->cam_xpos + 3 * camera_id;
        const double *camera_mat = data->cam_xmat + 9 * camera_id;
        const double focal = camera_width_ / (2.0 * std::tan(camera_fov_rad_ * 0.5));
        const double center_x = (camera_width_ - 1) * 0.5;
        const double center_y = (camera_height_ - 1) * 0.5;
        const size_t pixel_count =
            static_cast<size_t>(camera_width_) * static_cast<size_t>(camera_height_);
        std::vector<float> depth(pixel_count, std::numeric_limits<float>::quiet_NaN());
        std::vector<uint8_t> rgb(pixel_count * 3, 0);
        std::vector<mjtNum> directions(pixel_count * 3);
        std::vector<mjtNum> inverse_norms(pixel_count);
        std::vector<mjtNum> distances(pixel_count);
        std::vector<int> geom_ids(pixel_count);
        mjtByte geomgroup[6] = {1, 0, 0, 0, 0, 0};

        for (int v = 0; v < camera_height_; ++v) {
            for (int u = 0; u < camera_width_; ++u) {
                const size_t pixel =
                    static_cast<size_t>(v) * static_cast<size_t>(camera_width_) + u;
                const double optical_x = (u - center_x) / focal;
                const double optical_y = (v - center_y) / focal;
                const double inverse_norm =
                    1.0 / std::sqrt(optical_x * optical_x + optical_y * optical_y + 1.0);
                inverse_norms[pixel] = inverse_norm;
                const std::array<mjtNum, 3> dir_world = {
                    (camera_mat[0] * optical_x - camera_mat[1] * optical_y - camera_mat[2]) *
                        inverse_norm,
                    (camera_mat[3] * optical_x - camera_mat[4] * optical_y - camera_mat[5]) *
                        inverse_norm,
                    (camera_mat[6] * optical_x - camera_mat[7] * optical_y - camera_mat[8]) *
                        inverse_norm,
                };
                std::copy(dir_world.begin(), dir_world.end(), directions.begin() + 3 * pixel);
            }
        }

        const double corner_x = center_x / focal;
        const double corner_y = center_y / focal;
        const double corner_inverse_norm =
            1.0 / std::sqrt(corner_x * corner_x + corner_y * corner_y + 1.0);
        mj_multiRay(model, const_cast<mjData *>(data), origin, directions.data(), geomgroup, 1,
            frame.base_body_id, geom_ids.data(), distances.data(), static_cast<int>(pixel_count),
            camera_max_range_ / corner_inverse_norm);

        for (size_t pixel = 0; pixel < pixel_count; ++pixel) {
                const double distance = distances[pixel];
                const double optical_depth = distance * inverse_norms[pixel];
                const int geom_id = geom_ids[pixel];
                if (geom_id < 0 || optical_depth < camera_min_range_ ||
                    optical_depth > camera_max_range_) {
                    rgb[3 * pixel] = 24;
                    rgb[3 * pixel + 1] = 32;
                    rgb[3 * pixel + 2] = 40;
                    continue;
                }

                depth[pixel] = static_cast<float>(optical_depth);
                const float *rgba = model->geom_rgba + 4 * geom_id;
                const double shade = std::max(0.35, 1.0 - distance / (camera_max_range_ * 1.4));
                for (int channel = 0; channel < 3; ++channel) {
                    rgb[3 * pixel + channel] = static_cast<uint8_t>(
                        std::clamp(rgba[channel] * shade * 255.0, 0.0, 255.0));
                }
        }

        sensor_msgs::msg::Image rgb_msg;
        rgb_msg.header.stamp = stamp;
        rgb_msg.header.frame_id = camera_optical_frame_;
        rgb_msg.height = static_cast<uint32_t>(camera_height_);
        rgb_msg.width = static_cast<uint32_t>(camera_width_);
        rgb_msg.encoding = "rgb8";
        rgb_msg.is_bigendian = false;
        rgb_msg.step = static_cast<uint32_t>(camera_width_ * 3);
        rgb_msg.data = std::move(rgb);

        sensor_msgs::msg::Image depth_msg;
        depth_msg.header = rgb_msg.header;
        depth_msg.height = rgb_msg.height;
        depth_msg.width = rgb_msg.width;
        depth_msg.encoding = "32FC1";
        depth_msg.is_bigendian = false;
        depth_msg.step = static_cast<uint32_t>(camera_width_ * sizeof(float));
        depth_msg.data.resize(depth.size() * sizeof(float));
        std::memcpy(depth_msg.data.data(), depth.data(), depth_msg.data.size());

        sensor_msgs::msg::CameraInfo camera_info;
        camera_info.header = rgb_msg.header;
        camera_info.height = rgb_msg.height;
        camera_info.width = rgb_msg.width;
        camera_info.distortion_model = "plumb_bob";
        camera_info.k = {focal, 0.0, center_x, 0.0, focal, center_y, 0.0, 0.0, 1.0};
        camera_info.p = {focal, 0.0, center_x, 0.0, 0.0, focal,
            center_y, 0.0, 0.0, 0.0, 1.0, 0.0};

        PublishCameraOpticalTf(frame, stamp, camera_id);
        rgb_pub_->publish(rgb_msg);
        depth_pub_->publish(depth_msg);
        camera_info_pub_->publish(camera_info);
    }

    std::string robot_config_path_;
    std::string robot_name_;
    std::string scene_xml_path_;
    std::string scene_xml_override_;
    std::string sensor_mode_;
    std::string points_topic_;
    std::string odom_topic_;
    std::string odom_frame_;
    std::string base_footprint_frame_;
    std::string base_frame_;
    std::string lidar_frame_;
    std::string lidar_site_name_;
    std::string camera_name_;
    std::string camera_optical_frame_;
    std::string rgb_topic_;
    std::string depth_topic_;
    std::string camera_info_topic_;
    bool publish_lidar_ = true;
    bool publish_rgbd_ = false;
    bool publish_clock_ = true;
    double publish_rate_hz_ = 10.0;
    int horizontal_samples_ = 720;
    int vertical_samples_ = 16;
    double horizontal_fov_rad_ = 2.0 * kPi;
    double vertical_fov_rad_ = DegToRad(30.0);
    double min_range_ = 0.12;
    double max_range_ = 12.0;
    int camera_width_ = 320;
    int camera_height_ = 240;
    double camera_fov_rad_ = DegToRad(60.0);
    double camera_min_range_ = 0.1;
    double camera_max_range_ = 8.0;
    double camera_rate_hz_ = 10.0;
    double last_publish_time_ = -1.0;
    double last_camera_publish_time_ = -1.0;
    int num_dof_ = 0;
    std::vector<double> default_joint_pos_;
    std::vector<double> kp_;
    std::vector<double> kd_;

    std::unique_ptr<transport::TransportBase> transport_;
    std::unique_ptr<mujoco_sim::Simulator> simulator_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<LinglongRlMujocoLidarDriver>(rclcpp::NodeOptions{});
        node->Run();
    } catch (const std::exception &error) {
        std::cerr << "[humanoid_mujoco] " << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
