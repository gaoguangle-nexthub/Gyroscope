/**
  ******************************************************************************
  * @file    motor_control.h
  * @brief   One-shot MCU-side route controller.
  ******************************************************************************
  */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "can.h"

#define MOTOR_CONTROL_LEFT_ID                    1U
#define MOTOR_CONTROL_RIGHT_ID                   2U
#define MOTOR_CONTROL_LEFT_DIRECTION_SIGN       (-1)
#define MOTOR_CONTROL_RIGHT_DIRECTION_SIGN       1
#define MOTOR_CONTROL_WHEEL_COUNT                2U

#define MOTOR_CONTROL_ROUTE_BACK_AND_FORTH       0U
#define MOTOR_CONTROL_ROUTE_SQUARE               1U

#define MOTOR_CONTROL_HEADING_TOLERANCE_DEG      0.05f
#define MOTOR_CONTROL_HANDOFF_TOLERANCE_DEG      0.15f
#define MOTOR_CONTROL_MAX_TURN_TRIM_DEG          3.0f
#define MOTOR_CONTROL_MAX_HEADING_ERROR_DEG      3.0f
#define MOTOR_CONTROL_PLOT_LAYOUT_VERSION        1U

#define MOTOR_CONTROL_START_BLINK_COUNT          2U
#define MOTOR_CONTROL_START_BLINK_ON_MS          250U
#define MOTOR_CONTROL_START_BLINK_OFF_MS         250U
#define MOTOR_CONTROL_CONTROL_PERIOD_MS          10U
#define MOTOR_CONTROL_POSITION_POLL_MS           100U
#define MOTOR_CONTROL_MOVE_TIMEOUT_MS            60000U
#define MOTOR_CONTROL_ONLINE_TIMEOUT_MS          5000U
#define MOTOR_CONTROL_GYRO_TIMEOUT_MS            15000U
#define MOTOR_CONTROL_FEEDBACK_STALE_MS          1500U
#define MOTOR_CONTROL_HEADING_STALE_MS           250U
#define MOTOR_CONTROL_RATE_STALE_MS              150U
#define MOTOR_CONTROL_STALL_TIMEOUT_MS           4000U

typedef enum
{
  MOTOR_CONTROL_STATE_BOOT = 0,
  MOTOR_CONTROL_STATE_WAIT_CAN = 1,
  MOTOR_CONTROL_STATE_WAIT_GYRO = 2,
  MOTOR_CONTROL_STATE_WAIT_MOTORS = 3,
  MOTOR_CONTROL_STATE_READY = 4,
  MOTOR_CONTROL_STATE_ARMED = 5,
  MOTOR_CONTROL_STATE_RUNNING = 6,
  MOTOR_CONTROL_STATE_DONE = 7,
  MOTOR_CONTROL_STATE_ERROR = 8,
  MOTOR_CONTROL_STATE_STOPPED = 9
} MotorControl_State_t;

typedef enum
{
  MOTOR_CONTROL_PHASE_NONE = 0,
  MOTOR_CONTROL_PHASE_OUTBOUND = 1,
  MOTOR_CONTROL_PHASE_FAR_TURN = 2,
  MOTOR_CONTROL_PHASE_RETURN = 3,
  MOTOR_CONTROL_PHASE_START_TURN = 4,
  MOTOR_CONTROL_PHASE_FINAL_RETURN_TO_HEADING = 5,
  MOTOR_CONTROL_PHASE_RELEASING = 6,
  MOTOR_CONTROL_PHASE_SQUARE_EDGE = 7,
  MOTOR_CONTROL_PHASE_SQUARE_TURN = 8
} MotorControl_Phase_t;

typedef enum
{
  MOTOR_CONTROL_ERROR_NONE = 0,
  MOTOR_CONTROL_ERROR_GYRO_CALIBRATION = 1,
  MOTOR_CONTROL_ERROR_GYRO_INVALID = 2,
  MOTOR_CONTROL_ERROR_CAN = 3,
  MOTOR_CONTROL_ERROR_MOTOR_NOT_FOUND = 4,
  MOTOR_CONTROL_ERROR_ACK_TIMEOUT = 5,
  MOTOR_CONTROL_ERROR_POSITION_TIMEOUT = 6,
  MOTOR_CONTROL_ERROR_TARGET_TIMEOUT = 7,
  MOTOR_CONTROL_ERROR_MOTOR_REPORTED = 8,
  MOTOR_CONTROL_ERROR_STALLED = 9,
  MOTOR_CONTROL_ERROR_RANGE = 10,
  MOTOR_CONTROL_ERROR_EXTERNAL_CONTROL_CONFLICT = 11,
  MOTOR_CONTROL_ERROR_USER_STOP = 12,
  MOTOR_CONTROL_ERROR_INTERNAL = 13,
  MOTOR_CONTROL_ERROR_WIRELESS_LINK_LOST = 14,
  MOTOR_CONTROL_ERROR_UART_FAULT = 15
} MotorControl_Error_t;

typedef struct
{
  volatile uint32_t state;
  volatile uint32_t error;
  volatile uint32_t phase;
  volatile uint32_t round;
  volatile uint32_t run_requested;
  volatile uint32_t route_mode;
  volatile uint32_t configured_speed_tenths;
  volatile uint32_t configured_acceleration_tenths;
  volatile uint32_t configuration_ack_frames;
  volatile uint32_t configuration_ack_timeouts;
  volatile uint32_t config_version;
  volatile uint32_t config_build_id;
  volatile uint32_t control_updates;
  volatile uint32_t error_tick;
  volatile uint32_t task_stack_high_water_words;

  volatile float reference_heading_deg;
  volatile float lane_heading_deg;
  volatile float heading_deg;
  volatile float heading_error_deg;
  volatile float maximum_heading_error_deg;
  volatile float filtered_rate_dps;
  volatile float heading_area_deg_meters;
  volatile float area_integral_deg_meters_squared;
  volatile float area_heading_offset_deg;
  volatile float heading_integral_deg_seconds;
  volatile float commanded_correction_mps;
  volatile float cross_track_mm;
  volatile float pose_x_mm;
  volatile float pose_y_mm;
  volatile float final_heading_error_deg;
  volatile float final_endpoint_distance_mm;

  volatile int32_t left_start_position;
  volatile int32_t right_start_position;
  volatile int32_t left_target_position;
  volatile int32_t right_target_position;
  volatile int32_t left_position;
  volatile int32_t right_position;
  volatile int32_t left_remaining;
  volatile int32_t right_remaining;
  volatile int32_t last_left_speed_tenths;
  volatile int32_t last_right_speed_tenths;

  volatile uint32_t area_window_index;
  volatile uint32_t area_saturation_count;
  volatile uint32_t correction_saturation_count;
  volatile uint32_t rate_invalid_count;
  volatile uint32_t rate_saturation_count;
  volatile uint32_t stall_count;
  volatile uint32_t position_poll_attempts;
  volatile uint32_t position_poll_send_failures;
  volatile uint32_t ack_frames;
  volatile uint32_t target_ack_frames;

  volatile uint32_t left_heartbeat_frames;
  volatile uint32_t right_heartbeat_frames;
  volatile uint32_t left_position_frames;
  volatile uint32_t right_position_frames;
  volatile uint32_t left_completion_frames;
  volatile uint32_t right_completion_frames;
  volatile uint16_t motor_error_code;
  volatile uint8_t left_feedback_fresh;
  volatile uint8_t right_feedback_fresh;
  volatile uint8_t external_control_conflict;
  volatile uint8_t gyro_rate_saturated;
  volatile float area_straight_travel_m;
} MotorControl_DebugInfo_t;

extern volatile MotorControl_DebugInfo_t g_motor_control_debug;

/*
 * Stable layout for the wireless-SWD area plot.  Keep these fields separate
 * from MotorControl_DebugInfo_t so adding diagnostics does not silently move
 * the values consumed by Gyroscope_WFM.
 */
typedef struct
{
  volatile uint32_t layout_version;
  volatile float heading_area_deg_meters;
  volatile float area_straight_travel_m;
} MotorControl_PlotDebugInfo_t;

extern volatile MotorControl_PlotDebugInfo_t g_motor_control_plot_debug;

/**
 * @brief Record whether the one-shot marker was consumed before the scheduler.
 * @param run_requested true only for a verified programming-triggered boot.
 */
void MotorControl_Init(bool run_requested);

/** @brief FreeRTOS task implementing self-test, countdown and one selected route. */
void task_motor_control(void const *argument);

/** @brief Route one received CAN frame to the motor feedback state. */
void MotorControl_OnCanFrame(const CAN_Frame_t *frame);

/** @brief Poll motor positions; called from task_can_rx at a 10 ms cadence. */
void MotorControl_Service(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROL_H */
