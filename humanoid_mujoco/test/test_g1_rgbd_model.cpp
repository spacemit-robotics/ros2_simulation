/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>

#include <mujoco/mujoco.h>

#include "g1_rgbd_state.hpp"

void Check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void CheckDriverFeedback(int dof) {
    mujoco_sim::SimState state;
    state.num_dof = dof;
    state.joint_pos.resize(dof, 0.1);
    state.joint_vel.resize(dof, 0.0);
    state.base_quat = {0.8, 0.0, 0.0, 0.6};
    state.gyro = {0.0, 0.0, 0.01};
    state.time = 1.25;
    const auto output = g1_rgbd::ToRobotData(state);
    Check(output.environment == robot_base::RuntimeEnvironment::SIMULATION && output.time == state.time,
        "HMI must see the simulation environment and source timestamp");
    Check(output.has_joint_feedback && output.num_dof == dof &&
        output.joint_pos == state.joint_pos && output.joint_vel == state.joint_vel,
        "navigation handover needs joint feedback even at zero speed");
    Check(output.has_base_imu && output.base_quat == state.base_quat && output.gyro == state.gyro,
        "navigation handover needs the measured base orientation and angular velocity");
    state.base_quat = {};
    Check(!g1_rgbd::ToRobotData(state).has_base_imu, "missing IMU must not be reported as valid");
}

int main(int argc, char** argv) {
    try {
        Check(argc == 3, "expected original scene and RGBD scene paths");
        char error[2048] = {};
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> original(
            mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
        Check(original != nullptr, error);
        // Both scenes now include the same camera-equipped G1. Only the arena is different.
        Check(mj_name2id(original.get(), mjOBJ_GEOM, "slam_box_a") < 0 &&
            mj_name2id(original.get(), mjOBJ_TEXTURE, "g1_rgbd_floor_unique") < 0,
            "the original G1 scene must remain independent of the navigation arena");
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
            mj_loadXML(argv[2], nullptr, error, sizeof(error)), mj_deleteModel);
        Check(model != nullptr, error);
        Check(original->nq == model->nq && original->nv == model->nv && original->nu == model->nu,
            "adding RGBD must not change G1 degrees of freedom or actuator layout");
        Check(model->nu == 29, "expected 29 G1 actuators");
        CheckDriverFeedback(model->nu);
        std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
        mj_forward(model.get(), data.get());
        const int camera = mj_name2id(model.get(), mjOBJ_CAMERA, "rgbd_camera");
        const int torso = mj_name2id(model.get(), mjOBJ_BODY, "torso_link");
        Check(camera >= 0 && torso >= 0 && model->cam_bodyid[camera] == torso,
            "camera must be fixed to the articulated torso");
        const double expected[3] = {0.0576235, 0.01753, 0.42987};
        for (int axis = 0; axis < 3; ++axis)
            Check(std::abs(model->cam_pos[3 * camera + axis] - expected[axis]) < 1e-9,
                "D435 translation must match Unitree rev_1_0 URDF");
        const mjtNum* rotation = data->cam_xmat + 9 * camera;
        const mjtNum world_direction[3] = {-rotation[2], -rotation[5], -rotation[8]};
        mjtNum local_direction[3];
        mju_mulMatTVec(local_direction, data->xmat + 9 * torso, world_direction, 3, 3);
        Check(std::abs(local_direction[0] - std::cos(0.8307767239493009)) < 1e-9 &&
            std::abs(local_direction[1]) < 1e-9 &&
            std::abs(local_direction[2] + std::sin(0.8307767239493009)) < 1e-9,
            "optical +Z must look forward/down at the official D435 pitch");
        mjtByte groups[6] = {0, 0, 1, 0, 0, 0};
        int geom = -1;
        const auto distance = mj_ray(model.get(), data.get(), data->cam_xpos + 3 * camera,
            world_direction, groups, 1, -1, &geom);
        Check(distance > 0 && distance < 8 && geom == mj_name2id(model.get(), mjOBJ_GEOM, "floor"),
            "camera centre ray must see the floor, not the robot's head/torso");
        Check(mj_name2id(model.get(), mjOBJ_GEOM, "slam_box_a") >= 0,
            "RGBD environment must contain mapping/navigation obstacles");
        mjvOption viewer_options;
        mjv_defaultOption(&viewer_options);
        mjvCamera viewer_camera;
        mjv_defaultCamera(&viewer_camera);
        mjvScene viewer_scene;
        mjv_defaultScene(&viewer_scene);
        mjv_makeScene(model.get(), &viewer_scene, 2000);
        mjv_updateScene(model.get(), data.get(), &viewer_options, nullptr, &viewer_camera,
            mjCAT_ALL, &viewer_scene);
        const int floor = mj_name2id(model.get(), mjOBJ_GEOM, "floor");
        const int obstacle = mj_name2id(model.get(), mjOBJ_GEOM, "slam_box_a");
        bool floor_visible = false, obstacle_visible = false;
        for (int i = 0; i < viewer_scene.ngeom; ++i) {
            const auto& rendered = viewer_scene.geoms[i];
            if (rendered.objtype != mjOBJ_GEOM) continue;
            floor_visible = floor_visible || rendered.objid == floor;
            obstacle_visible = obstacle_visible || rendered.objid == obstacle;
        }
        mjv_freeScene(&viewer_scene);
        Check(floor_visible && obstacle_visible,
            "the default MuJoCo viewer must display the floor and navigation obstacles");
        std::cout << "G1 RGBD extrinsics, depth rays, viewer visibility and model isolation passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
