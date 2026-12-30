/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef G1_RGBD_STATE_HPP
#define G1_RGBD_STATE_HPP

#include <algorithm>

#include "mujoco_sim.h"
#include "robot_base.h"

namespace g1_rgbd {
inline robot_base::RobotData ToRobotData(const mujoco_sim::SimState& state) {
    robot_base::RobotData output;
    output.environment = robot_base::RuntimeEnvironment::SIMULATION;
    output.num_dof = state.num_dof;
    output.joint_pos = state.joint_pos;
    output.joint_vel = state.joint_vel;
    // HMI needs both measurement groups to confirm a stop before the next navigation command.
    output.has_joint_feedback = true;
    output.base_pos = state.base_pos;
    // MuJoCo leaves the quaternion zero for a model without a floating base.
    output.has_base_imu = std::any_of(state.base_quat.begin(), state.base_quat.end(),
        [](double value) { return value != 0.0; });
    if (output.has_base_imu) output.base_quat = state.base_quat;
    output.base_vel = state.base_vel;
    output.gyro = state.gyro;
    output.rpy = state.rpy;
    output.time = state.time;
    return output;
}
}  // namespace g1_rgbd

#endif  // G1_RGBD_STATE_HPP
