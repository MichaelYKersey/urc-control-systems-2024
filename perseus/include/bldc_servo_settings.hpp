#pragma once
#include <bldc_servo.hpp>

using sec = float;

namespace sjsu::perseus {

// track
constexpr bldc_perseus::pid_settings track_pid_settings = {
  .kp = 0.04,
  .ki = 0.00,
  .kd = 0.00,
};
constexpr bldc_perseus::physical_servo_values track_physical_servo_values = {
  .gear_ratio = 16915.5,  // 751.8 * 1 / 2 * 360 / 8 (for mm)
  .homing_limitswitch_position = 0,
  .angle_offset_from_wake = 0,
  .fight_gravity = 0,
  .high_clamped_value = 0.3,
  .low_clamped_value = -0.3,
  .homing_power = -0.15f,
  .homing_switch_pressed_high = false,
  .clockwise_positive = false
};

// shoulder
constexpr bldc_perseus::pid_settings shoulder_pid_settings = {
  .kp = 0.5,
  .ki = 0.00,
  .kd = 0.007,
};
constexpr bldc_perseus::physical_servo_values shoulder_physical_servo_values = {
  .gear_ratio = 73935.4,  // 5281.1 * 28 / 2
  .homing_limitswitch_position = -30,
  .angle_offset_from_wake = 0,
  .fight_gravity = 0,
  .high_clamped_value = 0.3,
  .low_clamped_value = -0.3,
  .homing_power = -0.2f,
  .homing_switch_pressed_high = false,
  .clockwise_positive = false
};

// elbow
constexpr bldc_perseus::pid_settings elbow_pid_settings = {
  .kp = 0.01,
  .ki = 0.00,
  .kd = 0.005,
};
constexpr bldc_perseus::physical_servo_values elbow_physical_servo_values = {
  .gear_ratio = 5281.1,  // 5281.1 * 2 / 2
  .homing_limitswitch_position = -30,
  .angle_offset_from_wake = 0,
  .fight_gravity = 0.15,
  .high_clamped_value = 0.1,
  .low_clamped_value = -0.3,
  .homing_power = 0.001f,
  .homing_switch_pressed_high = false,
  .clockwise_positive = false
};

// wrist_left
constexpr bldc_perseus::pid_settings wrist_left_pid_settings = {
  .kp = 0.005,
  .ki = 0.00,
  .kd = 0.00,
};
constexpr bldc_perseus::physical_servo_values
  wrist_left_physical_servo_values = { .gear_ratio = 2640.55,  // 5281.1 * 1 / 2
                                       .homing_limitswitch_position = 0,
                                       .angle_offset_from_wake = 0,
                                       .fight_gravity = 0.2,
                                       .high_clamped_value = 0.3,
                                       .low_clamped_value = -0.3,
                                       .homing_power = 0.0f,
                                       .homing_switch_pressed_high = false,
                                       .clockwise_positive = false };

// wrist_right
constexpr bldc_perseus::pid_settings wrist_right_pid_settings = {
  .kp = 0.005,
  .ki = 0.00,
  .kd = 0.00,
};
constexpr bldc_perseus::physical_servo_values
  wrist_right_physical_servo_values = { .gear_ratio =
                                          2640.55,  // 5281.1 * 1 / 2
                                        .homing_limitswitch_position = 0,
                                        .angle_offset_from_wake = 0,
                                        .fight_gravity = 0.2,
                                        .high_clamped_value = 0.3,
                                        .low_clamped_value = -0.3,
                                        .homing_power = 0.0f,
                                        .homing_switch_pressed_high = false,
                                        .clockwise_positive = true };

// end_effector
constexpr bldc_perseus::pid_settings end_effector_pid_settings = {
  .kp = 0.05,
  .ki = 0.00,
  .kd = 0.05,
};
constexpr bldc_perseus::physical_servo_values
  end_effector_physical_servo_values = { .gear_ratio =
                                           73935.4,  // 5281.1 * 28 / 2
                                         .homing_limitswitch_position = 0,
                                         .angle_offset_from_wake = 0,
                                         .fight_gravity = 0,
                                         .high_clamped_value = 0.45,
                                         .low_clamped_value = -0.45,
                                         .homing_power = 0.0f,
                                         .homing_switch_pressed_high = false,
                                         .clockwise_positive = false };

// Drive Steer Motor
constexpr bldc_perseus::pid_settings drive_default_pid_settings = { .kp = 0.001,
                                                                    .ki = 0,
                                                                    .kd = 0 };
// TODO update drive servo settings
constexpr bldc_perseus::physical_servo_values
  drive_default_physical_servo_values = {
    .gear_ratio = (5281.1 * 2.0) * (9.0 / 5.0),
    .homing_limitswitch_position = 22.5f,
    .fight_gravity = 0,
    .high_clamped_value = 0.3,
    .low_clamped_value = -0.3,
    .homing_power = 0.04f,
    .homing_switch_pressed_high = true,
    .clockwise_positive = false,
  };

constexpr bldc_perseus::pid_settings drive_front_left_pos_pid_settings =
  drive_default_pid_settings;
constexpr bldc_perseus::physical_servo_values
  drive_front_left_physical_servo_values = [] {
    auto settings = drive_default_physical_servo_values;
    settings.homing_limitswitch_position = 22.5f * 0;
    return settings;
  }();
constexpr bldc_perseus::pid_settings drive_front_right_pos_pid_settings =
  drive_default_pid_settings;
constexpr bldc_perseus::physical_servo_values
  drive_front_right_physical_servo_values = [] {
    auto settings = drive_default_physical_servo_values;
    settings.homing_limitswitch_position = 22.5f * 0;
    return settings;
  }();
constexpr bldc_perseus::pid_settings drive_back_left_pos_pid_settings =
  drive_default_pid_settings;
constexpr bldc_perseus::physical_servo_values
  drive_back_left_physical_servo_values = [] {
    auto settings = drive_default_physical_servo_values;
    settings.homing_limitswitch_position = 22.5f * 0;
    return settings;
  }();
constexpr bldc_perseus::pid_settings drive_back_right_pos_pid_settings =
  drive_default_pid_settings;
constexpr bldc_perseus::physical_servo_values
  drive_back_right_physical_servo_values = [] {
    auto settings = drive_default_physical_servo_values;
    settings.homing_limitswitch_position = 22.5f * 0;
    return settings;
  }();

}  // namespace sjsu::perseus
