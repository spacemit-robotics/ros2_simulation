/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @brief G1 v2 DRIVER and asynchronous RGBD observations from one MuJoCo instance.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <mujoco/mujoco.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "mujoco_sim.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_base.h"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "transport_executor.h"

namespace {
constexpr double kPi = 3.14159265358979323846;

builtin_interfaces::msg::Time Stamp(double time) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(std::floor(time));
    stamp.nanosec = static_cast<uint32_t>((time - stamp.sec) * 1e9);
    return stamp;
}

void Rotation(geometry_msgs::msg::Quaternion* output, const mjtNum* quaternion) {
    output->w = quaternion[0];
    output->x = quaternion[1];
    output->y = quaternion[2];
    output->z = quaternion[3];
}

class G1MujocoRgbdDriver final : public rclcpp::Node {
public:
    G1MujocoRgbdDriver() : Node("g1_mujoco_rgbd_driver") {
        const auto path = declare_parameter<std::string>("robot_config_path", "");
        if (path.empty()) throw std::invalid_argument("robot_config_path is required");
        const auto yaml = robot_base::YamlFile::Load(path);
        if (yaml.Read<std::string>("robot_base.name").value() != "g1")
            throw std::invalid_argument("the G1 RGBD driver requires robot_base.name: g1");
        const auto robot_dir = yaml.ToAbsPath(yaml.Read<std::string>("robot_base.robot_dir").value());
        auto scene = declare_parameter<std::string>("scene_xml", "scene_rgbd.xml");
        if (scene.empty()) throw std::invalid_argument("scene_xml must not be empty");
        if (scene.front() != '/') scene = robot_dir + "/resources/xml/" + scene;

        width_ = declare_parameter<int>("camera_width", 320);
        height_ = declare_parameter<int>("camera_height", 240);
        camera_rate_ = declare_parameter<double>("camera_rate_hz", 10.0);
        odom_rate_ = declare_parameter<double>("odom_rate_hz", 50.0);
        fov_ = declare_parameter<double>("camera_horizontal_fov_deg", 69.0);
        minimum_ = declare_parameter<double>("camera_min_range", 0.1);
        maximum_ = declare_parameter<double>("camera_max_range", 8.0);
        group_ = declare_parameter<int>("environment_geom_group", 2);
        if (width_ < 16 || width_ > 1280 || height_ < 16 || height_ > 720 ||
            !std::isfinite(camera_rate_) || camera_rate_ <= 0 || camera_rate_ > 60 ||
            !std::isfinite(odom_rate_) || odom_rate_ < camera_rate_ || odom_rate_ > 500 ||
            !std::isfinite(fov_) || fov_ <= 1 || fov_ >= 179 ||
            !std::isfinite(minimum_) || !std::isfinite(maximum_) || minimum_ <= 0 || maximum_ <= minimum_ ||
            group_ < 0 || group_ > 5)
            throw std::invalid_argument("invalid RGBD size, frequency, field of view, range or geometry group");
        camera_name_ = declare_parameter<std::string>("camera_name", "rgbd_camera");
        optical_frame_ = declare_parameter<std::string>("camera_optical_frame", "camera_rgb_optical_frame");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        footprint_frame_ = declare_parameter<std::string>("base_footprint_frame", "base_footprint");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        rgb_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", 2);
        depth_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw", 2);
        info_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", 2);
        odom_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        clock_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        transport_ = transport::CreateV2(path);
        if (!transport_->Init(path, transport::Role::DRIVER))
            throw std::runtime_error("failed to initialize G1 v2 DRIVER; stop any existing G1 driver first");
        simulator_ = std::make_unique<mujoco_sim::Simulator>(path, "g1",
            yaml.Read<int>("robot_base.num_dof").value(), scene,
            yaml.Read<std::vector<double>>("robot_base.default_joint_pos").value(),
            yaml.Read<std::vector<double>>("robot_base.kp").value(),
            yaml.Read<std::vector<double>>("robot_base.kd").value(), true);
        simulator_->SetObserveCallback([this](const auto& state, const auto& frame) { Observe(state, frame); });
        sensor_thread_ = std::thread([this]() { SensorLoop(); });
        RCLCPP_INFO(get_logger(), "G1 RGBD v2 DRIVER ready: %s (%dx%d, %.1f Hz)",
            scene.c_str(), width_, height_, camera_rate_);
    }

    ~G1MujocoRgbdDriver() override {
        {
            std::lock_guard<std::mutex> lock(sensor_mutex_);
            stopping_ = true;
        }
        sensor_condition_.notify_one();
        if (sensor_thread_.joinable()) sensor_thread_.join();
        if (snapshot_) mj_deleteData(snapshot_);
    }

    void Run() {
        auto last_mode = robot_base::ControlMode::POWER_OFF;
        simulator_->Run([&](const mujoco_sim::SimState& state) -> std::optional<mujoco_sim::SimControl> {
            robot_base::RobotData output;
            output.num_dof = state.num_dof;
            output.joint_pos = state.joint_pos;
            output.joint_vel = state.joint_vel;
            output.base_pos = state.base_pos;
            output.base_quat = state.base_quat;
            output.base_vel = state.base_vel;
            output.gyro = state.gyro;
            output.rpy = state.rpy;
            output.time = state.time;
            if (!transport_->SendStateV2(output, {})) throw std::runtime_error("G1 v2 state publish failed");
            robot_base::ControlCmd command, received;
            bool have_command = false;
            while (transport_->RecvControl(received)) {
                command = std::move(received);
                have_command = true;
            }
            if (!have_command) return std::nullopt;
            // Match the current native MuJoCo backend's actuation and suspension contract.
            if (command.actuation_mode != robot_base::ActuationMode::HYBRID &&
                command.actuation_mode != robot_base::ActuationMode::POSITION)
                throw std::runtime_error("G1 MuJoCo requires HYBRID or POSITION actuation");
            if (command.actuation_mode == robot_base::ActuationMode::HYBRID &&
                std::any_of(command.target_torque.begin(), command.target_torque.end(),
                    [](double torque) { return torque != 0; }))
                throw std::runtime_error("G1 MuJoCo does not support feed-forward torque");
            if (command.mode != last_mode) {
                if (command.mode == robot_base::ControlMode::RL) simulator_->SetAssistEnabled(false);
                else if (command.mode == robot_base::ControlMode::POWER_OFF ||
                    command.mode == robot_base::ControlMode::DAMP) simulator_->SetAssistEnabled(true);
                last_mode = command.mode;
            }
            return mujoco_sim::SimControl{command.enable, command.target_pos, command.target_vel, command.kp, command.kd};
        }, []() { return rclcpp::ok(); });
    }

private:
    void Observe(const mujoco_sim::SimState& state, const mujoco_sim::ObserveFrame& frame) {
        if (!snapshot_) {
            model_ = static_cast<const mjModel*>(frame.model);
            camera_id_ = mj_name2id(model_, mjOBJ_CAMERA, camera_name_.c_str());
            if (camera_id_ < 0) throw std::runtime_error("scene does not contain camera: " + camera_name_);
            floor_id_ = mj_name2id(model_, mjOBJ_GEOM, "floor");
            floor_texture_id_ = mj_name2id(model_, mjOBJ_TEXTURE, "g1_rgbd_floor_unique");
            if (floor_texture_id_ >= 0 && model_->tex_nchannel[floor_texture_id_] != 3)
                throw std::runtime_error("RGB floor texture must have three channels");
            snapshot_ = mj_makeData(model_);
            if (!snapshot_) throw std::runtime_error("failed to allocate MuJoCo RGBD snapshot");
        }
        if (last_odom_ < 0 || state.time < last_odom_ || state.time - last_odom_ >= 1.0 / odom_rate_) {
            last_odom_ = state.time;
            PublishOdometry(state, frame);
        }
        if (last_camera_ >= 0 && state.time >= last_camera_ && state.time - last_camera_ < 1.0 / camera_rate_) return;
        // Rendering never blocks the control/physics thread. Drop a capture if the worker is busy.
        std::unique_lock<std::mutex> lock(sensor_mutex_, std::try_to_lock);
        if (!lock.owns_lock() || pending_) return;
        mj_copyData(snapshot_, model_, static_cast<const mjData*>(frame.data));
        base_body_id_ = frame.base_body_id;
        // Every image needs the entire dynamic TF chain at its exact capture time,
        // even when the independent odometry cadence did not fall on this physics step.
        if (last_odom_ != state.time) {
            last_odom_ = state.time;
            PublishOdometry(state, frame);
        }
        last_camera_ = state.time;
        pending_ = true;
        lock.unlock();
        sensor_condition_.notify_one();
    }

    void PublishOdometry(const mujoco_sim::SimState& state, const mujoco_sim::ObserveFrame& frame) {
        const auto stamp = Stamp(state.time);
        rosgraph_msgs::msg::Clock clock;
        clock.clock = stamp;
        clock_->publish(clock);
        const auto* data = static_cast<const mjData*>(frame.data);
        const auto* model = static_cast<const mjModel*>(frame.model);
        const mjtNum* position = data->xpos + 3 * frame.base_body_id;
        const mjtNum* quaternion = data->xquat + 4 * frame.base_body_id;
        const double yaw = std::atan2(2 * (quaternion[0] * quaternion[3] + quaternion[1] * quaternion[2]),
            1 - 2 * (quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3]));
        const mjtNum yaw_q[4] = {std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
        mjtNum inverse_yaw[4], relative_q[4];
        mju_negQuat(inverse_yaw, yaw_q);
        mju_mulQuat(relative_q, inverse_yaw, quaternion);
        geometry_msgs::msg::TransformStamped footprint, base;
        footprint.header.stamp = base.header.stamp = stamp;
        footprint.header.frame_id = odom_frame_;
        footprint.child_frame_id = footprint_frame_;
        footprint.transform.translation.x = position[0];
        footprint.transform.translation.y = position[1];
        Rotation(&footprint.transform.rotation, yaw_q);
        base.header.frame_id = footprint_frame_;
        base.child_frame_id = base_frame_;
        base.transform.translation.z = position[2];
        Rotation(&base.transform.rotation, relative_q);
        // Publish the complete chain atomically, from one thread and one physical state.
        tf_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
            footprint, base, CameraTransform(data, frame.base_body_id, stamp)});
        nav_msgs::msg::Odometry odom;
        odom.header = footprint.header;
        odom.child_frame_id = footprint_frame_;
        odom.pose.pose.position.x = position[0];
        odom.pose.pose.position.y = position[1];
        Rotation(&odom.pose.pose.orientation, yaw_q);
        // MuJoCo free-joint qvel mixes world linear and local angular coordinates.
        // Request world spatial velocity, then express the planar twist in the child frame.
        mjtNum velocity[6];
        mj_objectVelocity(model, data, mjOBJ_BODY, frame.base_body_id, velocity, 0);
        odom.twist.twist.linear.x = std::cos(yaw) * velocity[3] + std::sin(yaw) * velocity[4];
        odom.twist.twist.linear.y = -std::sin(yaw) * velocity[3] + std::cos(yaw) * velocity[4];
        odom.twist.twist.angular.z = velocity[2];
        odom_->publish(odom);
    }

    geometry_msgs::msg::TransformStamped CameraTransform(const mjData* data, int base_body_id,
        const builtin_interfaces::msg::Time& stamp) const {
        const mjtNum* base_pos = data->xpos + 3 * base_body_id;
        const mjtNum* base_mat = data->xmat + 9 * base_body_id;
        const mjtNum* camera_pos = data->cam_xpos + 3 * camera_id_;
        const mjtNum* camera_mat = data->cam_xmat + 9 * camera_id_;
        mjtNum optical_mat[9], inverse_base[9], relative_mat[9], relative_pos[3], delta[3], q[4];
        for (int row = 0; row < 3; ++row) {
            // MuJoCo camera looks along -Z with +Y up; ROS optical uses +Z, +Y down.
            optical_mat[3 * row] = camera_mat[3 * row];
            optical_mat[3 * row + 1] = -camera_mat[3 * row + 1];
            optical_mat[3 * row + 2] = -camera_mat[3 * row + 2];
            delta[row] = camera_pos[row] - base_pos[row];
        }
        mju_transpose(inverse_base, base_mat, 3, 3);
        mju_mulMatMat(relative_mat, inverse_base, optical_mat, 3, 3, 3);
        mju_mulMatVec(relative_pos, inverse_base, delta, 3, 3);
        mju_mat2Quat(q, relative_mat);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = base_frame_;
        tf.child_frame_id = optical_frame_;
        tf.transform.translation.x = relative_pos[0];
        tf.transform.translation.y = relative_pos[1];
        tf.transform.translation.z = relative_pos[2];
        Rotation(&tf.transform.rotation, q);
        return tf;
    }

    void RenderRgbd() {
        const size_t pixels = static_cast<size_t>(width_) * height_;
        const double focal = width_ / (2 * std::tan(fov_ * kPi / 360));
        const double cx = (width_ - 1) / 2.0, cy = (height_ - 1) / 2.0;
        const mjtNum* origin = snapshot_->cam_xpos + 3 * camera_id_;
        const mjtNum* matrix = snapshot_->cam_xmat + 9 * camera_id_;
        std::vector<mjtNum> directions(pixels * 3), inverse_norm(pixels), distances(pixels);
        std::vector<int> geoms(pixels);
        for (int v = 0; v < height_; ++v) {
            for (int u = 0; u < width_; ++u) {
                const size_t i = static_cast<size_t>(v) * width_ + u;
                const double x = (u - cx) / focal, y = (v - cy) / focal;
                inverse_norm[i] = 1 / std::sqrt(x * x + y * y + 1);
                for (int row = 0; row < 3; ++row)
                    directions[3 * i + row] =
                        (matrix[3 * row] * x - matrix[3 * row + 1] * y - matrix[3 * row + 2]) * inverse_norm[i];
            }
        }
        mjtByte groups[6] = {};
        groups[group_] = 1;  // Environment only: no head/torso/limb self-returns.
        const double corner_scale = std::sqrt(1 + cx * cx / (focal * focal) + cy * cy / (focal * focal));
        mj_multiRay(model_, snapshot_, origin, directions.data(), groups, 1, -1,
            geoms.data(), distances.data(), static_cast<int>(pixels), maximum_ * corner_scale);
        std::vector<float> depth(pixels, std::numeric_limits<float>::quiet_NaN());
        sensor_msgs::msg::Image rgb;
        rgb.header.stamp = Stamp(snapshot_->time);
        rgb.header.frame_id = optical_frame_;
        rgb.width = width_;
        rgb.height = height_;
        rgb.encoding = "rgb8";
        rgb.step = width_ * 3;
        rgb.data.assign(pixels * 3, 24);
        for (size_t i = 0; i < pixels; ++i) {
            const double z = distances[i] * inverse_norm[i];
            if (geoms[i] < 0 || z < minimum_ || z > maximum_) continue;
            depth[i] = static_cast<float>(z);
            double shade = std::max(0.35, 1 - distances[i] / (maximum_ * 1.4));
            if (geoms[i] == floor_id_ && floor_texture_id_ >= 0) {
                // Read the same nonrepeating floor image shown by the MuJoCo viewer.
                const double x = origin[0] + distances[i] * directions[3 * i];
                const double y = origin[1] + distances[i] * directions[3 * i + 1];
                const double half_x = model_->geom_size[3 * floor_id_];
                const double half_y = model_->geom_size[3 * floor_id_ + 1];
                const int width = model_->tex_width[floor_texture_id_];
                const int height = model_->tex_height[floor_texture_id_];
                const int px = std::clamp(static_cast<int>(std::floor((x / (2 * half_x) + 0.5) * width)),
                    0, width - 1);
                const int py = std::clamp(static_cast<int>(std::floor((0.5 - y / (2 * half_y)) * height)),
                    0, height - 1);
                const size_t offset = model_->tex_adr[floor_texture_id_] + 3 * (py * width + px);
                shade = std::max(0.55, shade);
                for (int channel = 0; channel < 3; ++channel)
                    rgb.data[3 * i + channel] = static_cast<uint8_t>(model_->tex_data[offset + channel] * shade);
                continue;
            }
            if (model_->geom_type[geoms[i]] == mjGEOM_PLANE) {
                const auto x = static_cast<long>(std::floor((origin[0] + distances[i] * directions[3 * i]) * 4));
                const auto y = static_cast<long>(std::floor((origin[1] + distances[i] * directions[3 * i + 1]) * 4));
                if ((x + y) % 2) shade *= 0.45;
            }
            const float* rgba = model_->geom_rgba + 4 * geoms[i];
            for (int channel = 0; channel < 3; ++channel)
                rgb.data[3 * i + channel] = static_cast<uint8_t>(std::clamp(rgba[channel] * shade * 255, 0.0, 255.0));
        }
        sensor_msgs::msg::Image depth_message;
        depth_message.header = rgb.header;
        depth_message.width = width_;
        depth_message.height = height_;
        depth_message.encoding = "32FC1";
        depth_message.step = width_ * sizeof(float);
        depth_message.data.resize(depth.size() * sizeof(float));
        std::memcpy(depth_message.data.data(), depth.data(), depth_message.data.size());
        sensor_msgs::msg::CameraInfo info;
        info.header = rgb.header;
        info.width = width_;
        info.height = height_;
        info.distortion_model = "plumb_bob";
        info.d.assign(5, 0.0);
        info.k = {focal, 0, cx, 0, focal, cy, 0, 0, 1};
        info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        info.p = {focal, 0, cx, 0, 0, focal, cy, 0, 0, 0, 1, 0};
        rgb_->publish(rgb);
        depth_->publish(depth_message);
        info_->publish(info);
    }

    void SensorLoop() {
        try {
            std::unique_lock<std::mutex> lock(sensor_mutex_);
            while (true) {
                sensor_condition_.wait(lock, [this]() { return pending_ || stopping_; });
                if (stopping_) break;
                RenderRgbd();
                pending_ = false;
            }
        } catch (const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "G1 RGBD worker failed: %s", error.what());
            rclcpp::shutdown();
        }
    }

    int width_ = 320, height_ = 240, group_ = 2;
    double camera_rate_ = 10, odom_rate_ = 50, fov_ = 69, minimum_ = 0.1, maximum_ = 8;
    double last_odom_ = -1, last_camera_ = -1;
    std::string camera_name_, optical_frame_, base_frame_, footprint_frame_, odom_frame_;
    std::unique_ptr<transport::TransportBaseV2> transport_;
    std::unique_ptr<mujoco_sim::Simulator> simulator_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_, depth_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
    std::mutex sensor_mutex_;
    std::condition_variable sensor_condition_;
    std::thread sensor_thread_;
    bool pending_ = false, stopping_ = false;
    const mjModel* model_ = nullptr;
    mjData* snapshot_ = nullptr;
    int base_body_id_ = -1, camera_id_ = -1, floor_id_ = -1, floor_texture_id_ = -1;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<G1MujocoRgbdDriver>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        std::thread spin([&]() { executor.spin(); });
        try {
            node->Run();  // The GLFW viewer must remain on the main thread.
        } catch (...) {
            executor.cancel();
            spin.join();
            throw;
        }
        executor.cancel();
        spin.join();
    } catch (const std::exception& error) {
        std::cerr << "[g1_mujoco_rgbd_driver] " << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
