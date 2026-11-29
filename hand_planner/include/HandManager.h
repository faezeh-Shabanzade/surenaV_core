#pragma once
#ifndef HAND_MANAGER_H
#define HAND_MANAGER_H

#include "S5_hand.h"
#include "MinimumJerkInterpolation.h"
#include "hand_motion_utils.h"
#include "handwriting.h"
#include "FingerControl.h"
#include "eigen3/Eigen/Dense"
#include "eigen3/Eigen/Core"
#include <vector>
#include <string>
#include <iostream>
#include <fstream>
#include <ros/ros.h>
#include <ros/package.h>
#include "json.hpp"
#include <deque>
#include <mutex>
#include <thread>
#include <atomic>

// msgs & srvs
#include <std_srvs/Empty.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/JointState.h>
#include <gazebo_msgs/LinkStates.h>
#include <map>
#include "hand_planner/DetectionInfoArray.h"
#include "hand_planner/move_hand_single.h"
#include "hand_planner/move_hand_both.h"
#include "hand_planner/gripOnline.h"
#include "hand_planner/SetTargetClass.h"
#include "hand_planner/head_track.h"
#include "hand_planner/WriteString.h"
#include "hand_planner/PickAndMove.h"
#include "hand_planner/KeyboardJog.h"
#include "hand_planner/headkeyboardjog.h"
#include "hand_planner/MoveHandGeneral.h"
#include "hand_planner/MoveHandsGeneral.h"
#include "hand_planner/FingerControl.h"
#include "hand_planner/FingerScenario.h"
#include "hand_planner/FingerAnimation.h"
#include "hand_planner/arm_back_to_home.h"

using namespace std;
using namespace Eigen;
using json = nlohmann::json;

class HandManager {
public:
    HandManager(ros::NodeHandle *n);

    const std::vector<double>& getHandMotorCommands() const;
    const std::vector<double>& getHandGazeboCommands() const;
    const std::vector<double>& getHeadMotorCommands() const;
    const std::vector<double>& getHeadGazeboCommands() const;
    const std::vector<double>& getFingerMotorCommands() const;
    const std::vector<double>& getFingerGazeboCommands() const;
    // Finger control access (used by RobotManager's /set_joint_angle servo sync)
    FingerControl* getFingerControl() { return finger_control_.get(); }

private:
    ros::Subscriber camera_data_sub;
    ros::Subscriber joint_qc_sub;
    ros::Subscriber teleoperation_data_sub;
    ros::Subscriber micArray_data_sub;
    ros::Subscriber hand_keyboard_sub_;
    ros::Subscriber head_keyboard_sub_;
    ros::Subscriber hall_sensor_sub_;
    ros::Subscriber HJointSensorReadSub_;
    ros::ServiceServer move_hand_single_service;
    ros::ServiceServer move_hand_both_service;
    ros::ServiceServer grip_online_service;
    ros::ServiceServer set_target_class_service;
    ros::ServiceServer head_track_service;
    ros::ServiceServer teleoperation_service;
    ros::ServiceServer write_string_service_;
    ros::ServiceServer move_hand_relative_service_;
    ros::ServiceServer move_hand_keyboard_service_;
    ros::ServiceServer move_head_keyboard_service_;
    ros::ServiceServer move_hand_general_service_;
    ros::ServiceServer move_hand_general_left_service_;
    ros::ServiceServer move_hands_general_srv_;
    ros::ServiceServer finger_control_service_;
    ros::ServiceServer finger_scenario_service_;
    ros::ServiceServer finger_animation_service_;
    ros::ServiceServer arm_back_to_home_service_;
    ros::ServiceServer arm_home_service_;
    ros::ServiceServer hand_joints_sensor_read_service_;
    ros::Publisher publish_trigger_pub_;
    ros::WallTime hand_keyboard_last_input_;
    double hand_step_T_ = 1.0;
    double hand_max_dx_ = 0.08; 
    double hand_max_dyz_ = 0.30;

    S5_hand hand_func_R;
    S5_hand hand_func_L;
    MinimumJerkInterpolation coef_generator;
    
    // Finger control
    std::unique_ptr<FingerControl> finger_control_;

    VectorXd q_ra;
    VectorXd q_la;
    VectorXd q_init_r;
    VectorXd q_init_l;
    MatrixXd qref_r;
    MatrixXd qref_l;
    VectorXd next_ini_ee_posR;
    VectorXd next_ini_ee_posL;
    vector<double> last_q_gazebo;
    vector<double> last_q_motor;
    vector<double> hand_motor_commands_ = std::vector<double>(29, 0);
    vector<double> hand_gazebo_commands_ = std::vector<double>(29, 0.0);
    vector<double> head_motor_commands_ = std::vector<double>(3, 0.0);
    vector<double> head_gazebo_commands_ = std::vector<double>(3, 0.0);
    mutable std::mutex command_mutex_;
    Vector2d right_wrist_res_temp;
    Vector2d left_wrist_res_temp;

    
    double sum_r;
    double sum_l;
    int QcArr[29];
    // Latest /surenaV/joint_states snapshot. Written by HandJointSensorRead_callback
    // and read by service handlers on other AsyncSpinner threads, so it is guarded.
    sensor_msgs::JointState HJointSensorRead;
    mutable std::mutex hjoint_sensor_mutex_;
    bool hjoint_sensor_received_ = false;
    int hall_sensors_state[8] = {};
    // Set true the first time a /surena/hall_state message arrives. On the real
    // robot this proves the homing sensors are alive; in Gazebo no such
    // publisher exists, so arm_home uses a direct blend to the home pose
    // instead of the hall-sensor homing state machine.
    bool hall_sensors_seen_ = false;
    std_msgs::Float64MultiArray joint_angles_gazebo_;
    VectorXd q_rad_teleop;

    Eigen::VectorXd q_right_state_;
    Eigen::VectorXd q_right_baseline_;
    Eigen::Matrix3d R_right_state_;

    Eigen::VectorXd q_left_state_;
    Eigen::VectorXd q_left_baseline_;
    Eigen::Matrix3d R_left_state_;


    double T;
    int rate;
    bool right_state_init_;
    bool left_state_init_;

    bool hand_keyboard_enabled_ = false;
    bool isHandKeyboardTrajectoryEnabled = false;
    bool isHeadKeyboardActive = false;
    bool isHandKeyboardActive = false;
    int encoderResolution[2];
    int harmonicRatio[4];
    vector<int> pitch_range, roll_range, yaw_range;
    vector<int> pitch_command_range, roll_command_range, yaw_command_range;
    vector<int> wrist_command_range, wrist_yaw_range, wrist_right_range, wrist_left_range;

    double X, Y, Z;
    double tempX, tempY, tempZ;
    double h_pitch, h_roll, h_yaw;
    double Kp, Ky;
    double t_grip;
    double micArray_theta;
    double h_pitch_start_actual, h_yaw_start_actual, h_pitch_target_set, h_yaw_target_set, h_roll_start_actual, h_roll_target_set, head_motion_segment_duration;
    bool is_head_moving_segment;
    int interpolation_step_count, total_interpolation_steps;
    int target_class_id_ = 41;
    std::mutex target_mutex_;
    std::mutex hands_mutex_;
    std::deque<double> micArray_data_buffer;

    void object_detect_callback(const hand_planner::DetectionInfoArray &msg);
    void joint_qc_callback(const std_msgs::Int32MultiArray::ConstPtr &qcArray);
    void HandJointSensorRead_callback(const sensor_msgs::JointState::ConstPtr &jointstate);
    void teleoperation_callback(const std_msgs::Float64MultiArray &q_deg_teleop);
    void micArray_callback(const std_msgs::Float64 &msg);
    void hand_keyboard_callback(const std_msgs::Int32::ConstPtr& msg);
    void head_keyboard_callback(const std_msgs::Int32::ConstPtr& msg);
    void hallSensorCallback(const std_msgs::Int32& msg);
    void sendHandMotorCommands(const VectorXd& q_rad_right, const VectorXd& q_rad_left, const Vector3d& head_angles);
    void sendHeadMotorCommands(const Vector3d& head_angles);

    MatrixXd scenario_target(HandType type, string scenario, int i, VectorXd ee_pos, string ee_ini_pos);
    VectorXd reach_target(S5_hand& hand_model, VectorXd& q_arm, MatrixXd& qref_arm, double& sum_arm, VectorXd& q_init_arm, MatrixXd targets, string scenario, int M);
    // Trace a curve ("circle" / "circle2") by chaining min-jerk reaches through
    // circle waypoints, position-only QP (verified numerically: <=0.2 mm waypoint
    // error per hand, mirror-symmetric). See README "curve-drawing scenarios".
    VectorXd reach_curve(S5_hand& hand_model, VectorXd& q_arm, MatrixXd& qref_arm, double& sum_arm, VectorXd& q_init_arm, string scenario);
    VectorXd reach_drawA(S5_hand& hand_model, VectorXd& q_arm, MatrixXd& qref_arm, double& sum_arm, VectorXd& q_init_arm);
    Vector2d head_follow_hand(HandType type, const VectorXd& q_arm);

    bool single_hand(hand_planner::move_hand_single::Request &req, hand_planner::move_hand_single::Response &res);
    bool both_hands(hand_planner::move_hand_both::Request &req, hand_planner::move_hand_both::Response &res);
    bool grip_online(hand_planner::gripOnline::Request &req, hand_planner::gripOnline::Response &res);
    bool setTargetClassService(hand_planner::SetTargetClass::Request &req, hand_planner::SetTargetClass::Response &res);
    bool head_track_handler(hand_planner::head_track::Request &req, hand_planner::head_track::Response &res);
    bool teleoperation_handler(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res);
    bool write_string_handler(hand_planner::WriteString::Request &req, hand_planner::WriteString::Response &res);
    bool move_hand_relative_handler(hand_planner::PickAndMove::Request &req, hand_planner::PickAndMove::Response &res);
    bool move_hand_keyboard_handler(hand_planner::KeyboardJog::Request &req, hand_planner::KeyboardJog::Response &res);
    bool move_head_keyboard_handler(hand_planner::headkeyboardjog::Request &req, hand_planner::headkeyboardjog::Response &res);
    // --- Arm teleop helpers (keyboard end-effector jog, both arms) ---
    // Send one combined pose: the jogged arm carries q_moved, the other arm
    // holds its current state. Applies the delta convention (joints 0-3 sent
    // relative to the set-once baselines, wrist joints absolute).
    void publishJogPose(bool right_moved, const Eigen::VectorXd& q_moved);
    // Gazebo-only one-call homing: blend the sent arm channels from their
    // current value down to 0, then reset state/baseline to the default home.
    // Shared by arm_home_service_handler and the teleop SPACE key.
    bool blendArmsHomeGazebo();
    // Serializes jog/home motions: with the async spinner, key callbacks can
    // run concurrently and must never interleave two arm trajectories.
    std::mutex jog_mutex_;

    // --- Teleop pick (P key): live table-object poses from Gazebo ---
    ros::Subscriber gazebo_link_sub_;
    // Latest world-frame poses of the table_objects links (link name -> pose),
    // guarded by gazebo_pose_mutex_ (populated by the Gazebo callback thread,
    // consumed by the keyboard callback).
    std::map<std::string, geometry_msgs::Point> latest_object_poses_;
    std::mutex gazebo_pose_mutex_;
    void gazeboLinkStatesCallback(const gazebo_msgs::LinkStates::ConstPtr& msg);
    // Automated approach -> grip -> lift of the nearest table object.
    void pickNearest();
    // Automated place of the held object (set by pickNearest): lower onto the
    // freest reachable spot on the holding arm's side of the table, open the
    // fingers, retreat.
    void placeHeld();
    // --- teleop pick/place state (teleop mode only) ---
    // Set by a successful pickNearest: which arm holds which object, and the
    // grasp height (planner frame of that arm; tabletop + half object height).
    // placeHeld consumes it; manual Q/A grips are not tracked.
    bool teleop_holding_ = false;
    bool teleop_holding_right_ = true;
    std::string teleop_held_link_;
    double teleop_held_grasp_z_ = 0.0;
    bool move_hand_general_handler(hand_planner::MoveHandGeneral::Request &req, hand_planner::MoveHandGeneral::Response &res);
    bool move_hand_general_left_handler(hand_planner::MoveHandGeneral::Request &req, hand_planner::MoveHandGeneral::Response &res);
    bool move_hands_general_handler(hand_planner::MoveHandsGeneral::Request &req, hand_planner::MoveHandsGeneral::Response &res);
    bool arm_home_service_handler(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res);

    // Finger control services
    bool fingerControlService(hand_planner::FingerControl::Request &req, hand_planner::FingerControl::Response &res);
    bool fingerScenarioService(hand_planner::FingerScenario::Request &req, hand_planner::FingerScenario::Response &res);
    bool fingerAnimationService(hand_planner::FingerAnimation::Request &req, hand_planner::FingerAnimation::Response &res);
  
    bool arm_back_to_home_handler(hand_planner::arm_back_to_home::Request &req, hand_planner::arm_back_to_home::Response &res);
};

#endif
