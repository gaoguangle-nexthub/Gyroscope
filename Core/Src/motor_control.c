/**
  ******************************************************************************
  * @file    motor_control.c
  * @brief   One-shot MCU-side back-and-forth or square route controller.
  *
  * Route A only: a verified programming operation writes a marker in the
  * backup domain, and a reset consumes that marker exactly once.  Ordinary
  * resets without a marker remain stationary.
  ******************************************************************************
  */

#include "motor_control.h"

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "mcu_runtime_config.h"
#include "xv7001bb.h"

#include <math.h>

#if (MCU_CFG_ROUTE_MODE != MOTOR_CONTROL_ROUTE_BACK_AND_FORTH) && \
    (MCU_CFG_ROUTE_MODE != MOTOR_CONTROL_ROUTE_SQUARE)
#error "MCU_CFG_ROUTE_MODE must select a supported route"
#endif

#define MOTOR_CAN_QUERY_POSITION_ID       0x0408U
#define MOTOR_CAN_QUERY_RESPONSE_ID       0x0409U
#define MOTOR_CAN_RELEASE_OR_ENABLE_ID    0x0413U
#define MOTOR_CAN_SET_ACCEL_ID            0x0414U
#define MOTOR_CAN_SET_SPEED_ID            0x0415U
#define MOTOR_CAN_SET_TARGET_ID           0x0416U
#define MOTOR_CAN_ACK_ID                  0x041AU
#define MOTOR_CAN_INIT_ID                 0x0316U
#define MOTOR_CAN_BIND_ID                 0x0313U

#define MOTOR_CAN_ENABLE_COMMAND          0x5AU
#define MOTOR_CAN_RELEASE_COMMAND         0x4AU
#define MOTOR_CAN_QUERY_POSITION_COMMAND  0x08U
#define MOTOR_CAN_RELATIVE_TARGET         0x00U
#define MOTOR_WHEEL_DIAMETER_COMMAND      0x24U

#define MOTOR_HEARTBEAT_BASE_ID           0x0380U
#define MOTOR_REMAINING_BASE_ID           0x0420U
#define MOTOR_RESULT_BASE_ID              0x0100U
#define MOTOR_CAN_COMPLETION_NOTICE       0x1234U

#define MOTOR_CAN_ACCEPT_RETRY_MS         20U
#define MOTOR_CAN_CONFIG_ACK_TIMEOUT_MS   100U
#define MOTOR_CAN_CONFIG_ATTEMPTS         1U
#define MOTOR_SETTLE_READS                3U
#define MOTOR_ARRIVAL_PROGRESS_PERCENT    90U
#define MOTOR_COMPLETION_SETTLE_MS        120U
#define MOTOR_ACK_QUEUE_CAPACITY          8U

#define MOTOR_HEADING_LOW_SPEED_MPS       1.0f
#define MOTOR_HEADING_HIGH_SPEED_MPS      1.5f
#define MOTOR_HEADING_LOW_SPEED_KP        0.054f
#define MOTOR_HEADING_HIGH_SPEED_KP       0.048f
#define MOTOR_HEADING_KI                  0.008f
#define MOTOR_HEADING_KD                  0.0030f
#define MOTOR_HEADING_RATE_FILTER_ALPHA   0.12f
#define MOTOR_HEADING_INTEGRAL_LIMIT      0.50f
#define MOTOR_HEADING_INTEGRAL_BAND_DEG   1.0f

#define MOTOR_AREA_WINDOW_METERS          1.0f
#define MOTOR_AREA_KP                     0.40f
#define MOTOR_AREA_KI                     0.02f
#define MOTOR_AREA_KD                     0.30f
#define MOTOR_AREA_DEADBAND               0.005f
#define MOTOR_AREA_INTEGRAL_LIMIT         0.01f
#define MOTOR_AREA_NORMAL_LIMIT_DEG       0.60f
#define MOTOR_AREA_CLOSURE_LIMIT_DEG      0.70f
#define MOTOR_AREA_SLEW_DPS               0.30f
#define MOTOR_AREA_MIN_REMAINING_M        0.15f

#define MOTOR_SQUARE_AREA_KP                  0.20f
#define MOTOR_SQUARE_AREA_KI                  0.02f
#define MOTOR_SQUARE_AREA_KD                  0.10f
#define MOTOR_SQUARE_AREA_DEADBAND            0.005f
#define MOTOR_SQUARE_AREA_INTEGRAL_LIMIT      0.01f
#define MOTOR_SQUARE_AREA_NORMAL_LIMIT_DEG    0.40f
#define MOTOR_SQUARE_AREA_CLOSURE_LIMIT_DEG   0.50f
#define MOTOR_SQUARE_AREA_SLEW_DPS            0.30f
#define MOTOR_SQUARE_AREA_CUMULATIVE_LIMIT    1.0f
#define MOTOR_SQUARE_WORLD_RIGHT_MM_PER_LAP   5.0f
#define MOTOR_SQUARE_WORLD_DOWN_MM_PER_LAP    4.0f

#define MOTOR_STATIONARY_RATE_DPS         0.8f
#define MOTOR_HEADING_SETTLE_SAMPLES      2U
#define MOTOR_HEADING_SETTLE_TIMEOUT_MS   120U
#define MOTOR_STRAIGHT_STANDSTILL_SAMPLES 3U
#define MOTOR_STRAIGHT_STANDSTILL_TIMEOUT_MS 500U
#define MOTOR_STRAIGHT_HEADING_RANGE_DEG  0.08f
#define MOTOR_RATE_INVALID_LIMIT          10U
#define MOTOR_RATE_SATURATION_LIMIT       3U

#define MOTOR_TURN_WHEEL_MM_PER_DEG       \
  (3.14159265f * MCU_CFG_TRACK_WIDTH_MM / 360.0f)

typedef struct
{
  uint8_t device_id;
  int8_t direction_sign;
  uint8_t torque_level;
  volatile bool heartbeat_seen;
  volatile uint32_t heartbeat_tick;
  volatile bool position_seen;
  volatile int32_t position;
  volatile uint32_t position_tick;
  volatile uint32_t position_sequence;
  volatile bool remaining_seen;
  volatile int32_t remaining;
  volatile uint32_t remaining_tick;
  volatile uint32_t completion_sequence;
  volatile bool error_seen;
  volatile uint16_t error_code;
  uint32_t next_query_tick;
  int32_t start_position;
  int32_t target_position;
  uint32_t completion_at_start;
} MotorWheel_t;

typedef struct
{
  uint16_t original_id;
  uint8_t device_id;
  uint8_t reserved;
} MotorAckEvent_t;

typedef struct
{
  bool initialized;
  bool bypass_slew_once;
  float leg_length_m;
  float cumulative_area;
  float integral_area_error;
  float previous_travel_m;
  float previous_signed_error_deg;
  float previous_area_error;
  float previous_offset_deg;
  float previous_elapsed_s;
  uint32_t window_index;
} HeadingAreaState_t;

typedef struct
{
  float low_speed_kp;
  float high_speed_kp;
  float integral_gain;
  float rate_gain;
  float integral_limit;
  float integral_band_deg;
  bool reset_integral_on_sign_change;
} StraightTuning_t;

typedef struct
{
  float error_gain;
  float integral_gain;
  float derivative_gain;
  float area_deadband;
  float integral_limit;
  float normal_heading_limit_deg;
  float closure_heading_limit_deg;
  float heading_slew_dps;
  float cumulative_area_limit;
  bool use_remaining_distance_closure;
  bool reset_integral_on_area_crossing;
  bool lock_segment_offset;
} HeadingAreaTuning_t;

static const uint8_t s_left_serial[7] =
    {0x19U, 0x0AU, 0x09U, 0x07U, 0xAAU, 0xCFU, 0x00U};
static const uint8_t s_right_serial[7] =
    {0x19U, 0x0AU, 0x11U, 0x07U, 0x4DU, 0xEDU, 0x00U};

static MotorWheel_t s_wheels[MOTOR_CONTROL_WHEEL_COUNT] =
{
  {
    .device_id = MOTOR_CONTROL_LEFT_ID,
    .direction_sign = MOTOR_CONTROL_LEFT_DIRECTION_SIGN,
    .torque_level = MCU_CFG_TORQUE_LEVEL
  },
  {
    .device_id = MOTOR_CONTROL_RIGHT_ID,
    .direction_sign = MOTOR_CONTROL_RIGHT_DIRECTION_SIGN,
    .torque_level = MCU_CFG_TORQUE_LEVEL
  }
};

volatile MotorControl_DebugInfo_t g_motor_control_debug;
volatile MotorControl_PlotDebugInfo_t g_motor_control_plot_debug =
{
  .layout_version = MOTOR_CONTROL_PLOT_LAYOUT_VERSION
};

#if MCU_CFG_ROUTE_MODE == MOTOR_CONTROL_ROUTE_BACK_AND_FORTH

static const StraightTuning_t s_back_and_forth_straight_tuning =
{
  .low_speed_kp = MOTOR_HEADING_LOW_SPEED_KP,
  .high_speed_kp = MOTOR_HEADING_HIGH_SPEED_KP,
  .integral_gain = MOTOR_HEADING_KI,
  .rate_gain = MOTOR_HEADING_KD,
  .integral_limit = MOTOR_HEADING_INTEGRAL_LIMIT,
  .integral_band_deg = MOTOR_HEADING_INTEGRAL_BAND_DEG,
  .reset_integral_on_sign_change = true
};

static const HeadingAreaTuning_t s_back_and_forth_area_tuning =
{
  .error_gain = MOTOR_AREA_KP,
  .integral_gain = MOTOR_AREA_KI,
  .derivative_gain = MOTOR_AREA_KD,
  .area_deadband = MOTOR_AREA_DEADBAND,
  .integral_limit = MOTOR_AREA_INTEGRAL_LIMIT,
  .normal_heading_limit_deg = MOTOR_AREA_NORMAL_LIMIT_DEG,
  .closure_heading_limit_deg = MOTOR_AREA_CLOSURE_LIMIT_DEG,
  .heading_slew_dps = MOTOR_AREA_SLEW_DPS,
  .cumulative_area_limit = 0.0f,
  .use_remaining_distance_closure = true,
  .reset_integral_on_area_crossing = false,
  .lock_segment_offset = true
};

static HeadingAreaState_t s_back_and_forth_area;

#else

static const StraightTuning_t s_square_straight_tuning =
{
  .low_speed_kp = MOTOR_HEADING_LOW_SPEED_KP,
  .high_speed_kp = MOTOR_HEADING_HIGH_SPEED_KP,
  .integral_gain = MOTOR_HEADING_KI,
  .rate_gain = MOTOR_HEADING_KD,
  .integral_limit = MOTOR_HEADING_INTEGRAL_LIMIT,
  .integral_band_deg = MOTOR_HEADING_INTEGRAL_BAND_DEG,
  .reset_integral_on_sign_change = true
};

static const HeadingAreaTuning_t s_square_area_tuning =
{
  .error_gain = MOTOR_SQUARE_AREA_KP,
  .integral_gain = MOTOR_SQUARE_AREA_KI,
  .derivative_gain = MOTOR_SQUARE_AREA_KD,
  .area_deadband = MOTOR_SQUARE_AREA_DEADBAND,
  .integral_limit = MOTOR_SQUARE_AREA_INTEGRAL_LIMIT,
  .normal_heading_limit_deg = MOTOR_SQUARE_AREA_NORMAL_LIMIT_DEG,
  .closure_heading_limit_deg = MOTOR_SQUARE_AREA_CLOSURE_LIMIT_DEG,
  .heading_slew_dps = MOTOR_SQUARE_AREA_SLEW_DPS,
  .cumulative_area_limit = MOTOR_SQUARE_AREA_CUMULATIVE_LIMIT,
  .use_remaining_distance_closure = true,
  .reset_integral_on_area_crossing = false,
  .lock_segment_offset = true
};

static HeadingAreaState_t s_square_north_south_area;
static HeadingAreaState_t s_square_east_west_area;

#endif
static volatile bool s_run_requested;
static volatile bool s_motion_active;
static volatile bool s_position_polling_enabled;
static volatile bool s_external_control_conflict;
static volatile bool s_motor_error_seen;
static volatile uint16_t s_motor_error_code;
static volatile uint32_t s_ack_sequence;
static volatile uint16_t s_ack_original_id;
static volatile uint8_t s_ack_device_id;
static MotorAckEvent_t s_ack_events[MOTOR_ACK_QUEUE_CAPACITY];
static uint8_t s_ack_read_index;
static uint8_t s_ack_write_index;
static uint8_t s_ack_event_count;

static uint32_t s_last_gyro_sequence;
static uint32_t s_last_heading_tick;
static uint32_t s_last_rate_tick;
static uint32_t s_consecutive_invalid_rate;
static uint32_t s_consecutive_saturated_rate;
static uint32_t s_last_heading_control_tick;
static float s_pose_x_mm;
static float s_pose_y_mm;

static void release_both_wheels(void);
static bool wait_for_wheel_feedback(MotorWheel_t *wheel,
                                    uint32_t timeout_ms);

static bool elapsed_reached(uint32_t start, uint32_t duration_ms)
{
  return (uint32_t)(HAL_GetTick() - start) >= duration_ms;
}

static uint32_t abs_i32(int32_t value)
{
  return (value < 0) ? (uint32_t)(-(value + 1)) + 1U : (uint32_t)value;
}

static float abs_f32(float value)
{
  return (value < 0.0f) ? -value : value;
}

static float clamp_f32(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

static float normalize_heading(float angle)
{
  while (angle > 180.0f)
  {
    angle -= 360.0f;
  }
  while (angle <= -180.0f)
  {
    angle += 360.0f;
  }
  return angle;
}

static void integrate_pose_step(float previous_center_mm,
                                float current_center_mm,
                                float previous_heading_deg,
                                float current_heading_deg)
{
  float center_delta_mm = current_center_mm - previous_center_mm;
  float heading_delta_deg;
  float midpoint_deg;
  float midpoint_rad;

  if (abs_f32(center_delta_mm) < 0.0001f)
  {
    return;
  }

  heading_delta_deg =
      normalize_heading(current_heading_deg - previous_heading_deg);
  midpoint_deg = previous_heading_deg + (heading_delta_deg * 0.5f);
  midpoint_rad = midpoint_deg * 3.14159265f / 180.0f;
  s_pose_x_mm += center_delta_mm * cosf(midpoint_rad);
  s_pose_y_mm += center_delta_mm * sinf(midpoint_rad);
  g_motor_control_debug.pose_x_mm = s_pose_x_mm;
  g_motor_control_debug.pose_y_mm = s_pose_y_mm;
  g_motor_control_debug.cross_track_mm = s_pose_y_mm;
}

static int32_t round_to_i32(float value)
{
  return (value >= 0.0f)
      ? (int32_t)(value + 0.5f)
      : (int32_t)(value - 0.5f);
}

static uint32_t speed_to_tenths(float meters_per_second)
{
  float value = abs_f32(meters_per_second) * 10000.0f;

  if (value < 1.0f)
  {
    value = 1.0f;
  }
  return (uint32_t)(value + 0.5f);
}

static uint32_t turn_speed_tenths(void)
{
  return speed_to_tenths(
      MCU_CFG_TURN_SPEED_DPS *
      MOTOR_TURN_WHEEL_MM_PER_DEG / 1000.0f);
}

static uint32_t turn_acceleration_tenths(void)
{
  return speed_to_tenths(
      MCU_CFG_TURN_ACCEL_DPS2 *
      MOTOR_TURN_WHEEL_MM_PER_DEG / 1000.0f);
}

static int32_t read_i32_le(const uint8_t *data)
{
  uint32_t raw = ((uint32_t)data[0]) |
                 ((uint32_t)data[1] << 8U) |
                 ((uint32_t)data[2] << 16U) |
                 ((uint32_t)data[3] << 24U);
  return (int32_t)raw;
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
  data[2] = (uint8_t)(value >> 16U);
  data[3] = (uint8_t)(value >> 24U);
}

static uint32_t tick_age(uint32_t tick)
{
  return HAL_GetTick() - tick;
}

static void led_on(void)
{
  HAL_GPIO_WritePin(LEDT1_GPIO_Port, LEDT1_Pin, GPIO_PIN_RESET);
}

static void led_off(void)
{
  HAL_GPIO_WritePin(LEDT1_GPIO_Port, LEDT1_Pin, GPIO_PIN_SET);
}

static void set_error(uint32_t error)
{
  if (g_motor_control_debug.error == MOTOR_CONTROL_ERROR_NONE)
  {
    g_motor_control_debug.error = error;
    g_motor_control_debug.error_tick = HAL_GetTick();
  }
}

static void clear_ack_events(void)
{
  taskENTER_CRITICAL();
  s_ack_read_index = 0U;
  s_ack_write_index = 0U;
  s_ack_event_count = 0U;
  taskEXIT_CRITICAL();
}

static void enqueue_ack_event(uint16_t original_id, uint8_t device_id)
{
  taskENTER_CRITICAL();
  if (s_ack_event_count >= MOTOR_ACK_QUEUE_CAPACITY)
  {
    s_ack_read_index =
        (uint8_t)((s_ack_read_index + 1U) % MOTOR_ACK_QUEUE_CAPACITY);
    s_ack_event_count--;
  }
  s_ack_events[s_ack_write_index].original_id = original_id;
  s_ack_events[s_ack_write_index].device_id = device_id;
  s_ack_events[s_ack_write_index].reserved = 0U;
  s_ack_write_index =
      (uint8_t)((s_ack_write_index + 1U) % MOTOR_ACK_QUEUE_CAPACITY);
  s_ack_event_count++;
  taskEXIT_CRITICAL();
}

static bool dequeue_ack_event(MotorAckEvent_t *event)
{
  bool available;

  taskENTER_CRITICAL();
  available = s_ack_event_count != 0U;
  if (available)
  {
    *event = s_ack_events[s_ack_read_index];
    s_ack_read_index =
        (uint8_t)((s_ack_read_index + 1U) % MOTOR_ACK_QUEUE_CAPACITY);
    s_ack_event_count--;
  }
  taskEXIT_CRITICAL();
  return available;
}

static bool motion_can_send(uint16_t id,
                            const uint8_t *data,
                            uint8_t length)
{
  uint32_t start = HAL_GetTick();

  do
  {
    if (CAN_SendStandard(id, data, length) == HAL_OK)
    {
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(2U));
  } while (!elapsed_reached(start, MOTOR_CAN_ACCEPT_RETRY_MS));

  return false;
}

static bool send_repeated_unacked(uint16_t id,
                                  const uint8_t *data,
                                  uint8_t length,
                                  uint8_t repeats)
{
  uint8_t index;

  for (index = 0U; index < repeats; ++index)
  {
    if (!motion_can_send(id, data, length))
    {
      return false;
    }
    if ((index + 1U) < repeats)
    {
      vTaskDelay(pdMS_TO_TICKS(5U));
    }
  }
  return true;
}

static bool send_target_pair_once(int32_t left_target,
                                  int32_t right_target)
{
  uint8_t left_data[6] = {0U};
  uint8_t right_data[6] = {0U};
  HAL_StatusTypeDef left_status = HAL_BUSY;
  HAL_StatusTypeDef right_status = HAL_BUSY;

  write_u32_le(left_data, (uint32_t)left_target);
  left_data[4] = s_wheels[0].device_id;
  left_data[5] = MOTOR_CAN_RELATIVE_TARGET;
  write_u32_le(right_data, (uint32_t)right_target);
  right_data[4] = s_wheels[1].device_id;
  right_data[5] = MOTOR_CAN_RELATIVE_TARGET;

  /*
   * A relative target is sent exactly once per wheel.  Both commands are
   * queued together so a controller issue cannot start only one side.
   */
  taskENTER_CRITICAL();
  if (CAN_IsReady() &&
      (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) >= 2U))
  {
    left_status = CAN_SendStandard(MOTOR_CAN_SET_TARGET_ID,
                                   left_data,
                                   sizeof(left_data));
    if (left_status == HAL_OK)
    {
      right_status = CAN_SendStandard(MOTOR_CAN_SET_TARGET_ID,
                                      right_data,
                                      sizeof(right_data));
    }
  }
  taskEXIT_CRITICAL();

  if ((left_status != HAL_OK) || (right_status != HAL_OK))
  {
    set_error(MOTOR_CONTROL_ERROR_CAN);
    return false;
  }
  return true;
}

static bool request_position_now(MotorWheel_t *wheel)
{
  uint8_t data[2];

  data[0] = wheel->device_id;
  data[1] = MOTOR_CAN_QUERY_POSITION_COMMAND;
  return CAN_SendStandard(MOTOR_CAN_QUERY_POSITION_ID,
                          data,
                          sizeof(data)) == HAL_OK;
}

static bool query_position(MotorWheel_t *wheel, int32_t *position)
{
  uint32_t sequence = wheel->position_sequence;
  uint32_t start = HAL_GetTick();

  if (!motion_can_send(MOTOR_CAN_QUERY_POSITION_ID,
                       (const uint8_t[]){
                           wheel->device_id,
                           MOTOR_CAN_QUERY_POSITION_COMMAND},
                       2U))
  {
    set_error(MOTOR_CONTROL_ERROR_CAN);
    return false;
  }

  while (!elapsed_reached(start, 700U))
  {
    if (wheel->position_sequence != sequence)
    {
      *position = wheel->position;
      return true;
    }
    if (s_motor_error_seen)
    {
      set_error(MOTOR_CONTROL_ERROR_MOTOR_REPORTED);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5U));
  }

  set_error(MOTOR_CONTROL_ERROR_POSITION_TIMEOUT);
  return false;
}

static bool wheel_is_online(const MotorWheel_t *wheel)
{
  return wheel->heartbeat_seen &&
         wheel->position_seen &&
         (tick_age(wheel->heartbeat_tick) <=
          MOTOR_CONTROL_FEEDBACK_STALE_MS) &&
         (tick_age(wheel->position_tick) <=
          MOTOR_CONTROL_FEEDBACK_STALE_MS);
}

static bool both_wheels_online(void)
{
  return wheel_is_online(&s_wheels[0]) &&
         wheel_is_online(&s_wheels[1]);
}

static bool wait_for_motor_feedback(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();

  while (!elapsed_reached(start, timeout_ms))
  {
    if (both_wheels_online())
    {
      return true;
    }
    (void)request_position_now(&s_wheels[0]);
    (void)request_position_now(&s_wheels[1]);
    vTaskDelay(pdMS_TO_TICKS(20U));
  }
  return false;
}

static bool wait_for_wheel_feedback(MotorWheel_t *wheel,
                                    uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();

  while (!elapsed_reached(start, timeout_ms))
  {
    if (wheel_is_online(wheel))
    {
      return true;
    }
    (void)request_position_now(wheel);
    vTaskDelay(pdMS_TO_TICKS(20U));
  }
  return false;
}

static void reset_next_position_poll(void)
{
  uint32_t now = HAL_GetTick();

  s_wheels[0].next_query_tick = now;
  s_wheels[1].next_query_tick =
      now + (MOTOR_CONTROL_POSITION_POLL_MS / 2U);
}

static void service_position_poll(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t index;

  for (index = 0U; index < MOTOR_CONTROL_WHEEL_COUNT; ++index)
  {
    MotorWheel_t *wheel = &s_wheels[index];

    if ((int32_t)(now - wheel->next_query_tick) >= 0)
    {
      g_motor_control_debug.position_poll_attempts++;
      if (request_position_now(wheel))
      {
        wheel->next_query_tick = now + MOTOR_CONTROL_POSITION_POLL_MS;
      }
      else
      {
        g_motor_control_debug.position_poll_send_failures++;
      }
    }
  }
}

void MotorControl_Service(void)
{
  if (s_position_polling_enabled)
  {
    service_position_poll();
  }
}

static void release_both_wheels(void)
{
  uint8_t data[5] = {MOTOR_CAN_RELEASE_COMMAND, 0U, 0U, 0U, 0U};
  uint8_t repeat;
  uint8_t index;

  /*
   * Release is a safety command.  Do not silently drop it when a CAN
   * mailbox is temporarily busy, and repeat both sides so stopping cannot
   * leave one wheel enabled merely because its single frame was lost.
   */
  for (repeat = 0U; repeat < 3U; ++repeat)
  {
    for (index = 0U; index < MOTOR_CONTROL_WHEEL_COUNT; ++index)
    {
      data[4] = s_wheels[index].device_id;
      (void)motion_can_send(MOTOR_CAN_RELEASE_OR_ENABLE_ID,
                            data,
                            sizeof(data));
    }
    vTaskDelay(pdMS_TO_TICKS(5U));
  }
}

static bool configure_wheel_value(MotorWheel_t *wheel,
                                  uint16_t command_id,
                                  uint32_t value)
{
  uint8_t data[5] = {0U};
  uint8_t attempt;
  MotorAckEvent_t event;

  write_u32_le(data, value);
  data[4] = wheel->device_id;
  clear_ack_events();
  for (attempt = 0U; attempt < MOTOR_CAN_CONFIG_ATTEMPTS; ++attempt)
  {
    uint32_t start;

    if (!motion_can_send(command_id, data, sizeof(data)))
    {
      set_error(MOTOR_CONTROL_ERROR_CAN);
      return false;
    }
    start = HAL_GetTick();
    while (!elapsed_reached(
        start,
        MOTOR_CAN_CONFIG_ACK_TIMEOUT_MS))
    {
      while (dequeue_ack_event(&event))
      {
        if ((event.original_id == command_id) &&
            ((event.device_id == 0U) ||
             (event.device_id == wheel->device_id)))
        {
          g_motor_control_debug.configuration_ack_frames++;
          return true;
        }
      }
      if (s_motor_error_seen)
      {
        set_error(MOTOR_CONTROL_ERROR_MOTOR_REPORTED);
        return false;
      }
      vTaskDelay(pdMS_TO_TICKS(5U));
    }
  }

  /*
   * Some controller firmware applies 0x0414/0x0415 but does not emit a
   * matching 0x041A acknowledgement for every command.  All attempts above
   * were queued successfully; a fresh heartbeat and position response prove
   * that the wheel is still communicating.  Treat that as a diagnostic
   * warning instead of stopping the whole route.  A wheel with stale feedback
   * remains a hard ACK failure so a physically disconnected motor cannot run.
   */
  if (wheel_is_online(wheel))
  {
    g_motor_control_debug.configuration_ack_timeouts++;
    return true;
  }

  set_error(MOTOR_CONTROL_ERROR_ACK_TIMEOUT);
  return false;
}

static bool configure_wheel(uint32_t speed_tenths,
                            uint32_t acceleration_tenths)
{
  uint8_t index;

  for (index = 0U; index < MOTOR_CONTROL_WHEEL_COUNT; ++index)
  {
    if (!configure_wheel_value(&s_wheels[index],
                               MOTOR_CAN_SET_SPEED_ID,
                               speed_tenths) ||
        !configure_wheel_value(&s_wheels[index],
                               MOTOR_CAN_SET_ACCEL_ID,
                               acceleration_tenths))
    {
      return false;
    }
  }
  g_motor_control_debug.configured_speed_tenths = speed_tenths;
  g_motor_control_debug.configured_acceleration_tenths =
      acceleration_tenths;
  return true;
}

static bool configure_wheel_for_motion(uint32_t speed_tenths,
                                       uint32_t acceleration_tenths)
{
  return configure_wheel(speed_tenths, acceleration_tenths);
}

static bool enable_both_wheels(void)
{
  uint8_t data[5] = {MOTOR_CAN_ENABLE_COMMAND, 0U, 0U, 0U, 0U};
  uint8_t index;

  for (index = 0U; index < MOTOR_CONTROL_WHEEL_COUNT; ++index)
  {
    data[4] = s_wheels[index].device_id;
    if (!send_repeated_unacked(MOTOR_CAN_RELEASE_OR_ENABLE_ID,
                               data,
                               sizeof(data),
                               2U))
    {
      set_error(MOTOR_CONTROL_ERROR_CAN);
      return false;
    }
  }
  return true;
}

static bool initialize_wheel(MotorWheel_t *wheel)
{
  const uint8_t *serial =
      (wheel->device_id == MOTOR_CONTROL_LEFT_ID)
          ? s_left_serial
          : s_right_serial;
  uint8_t bind_data[8];
  uint8_t torque_data[8];
  uint8_t diameter[4];
  uint8_t index;

  for (index = 0U; index < 7U; ++index)
  {
    bind_data[index] = serial[index];
  }
  bind_data[7] = wheel->device_id;

  torque_data[0] = 0xB4U;
  torque_data[1] = 0xCFU;
  torque_data[2] = 0xCFU;
  torque_data[3] =
      (uint8_t)((wheel->torque_level << 4U) | wheel->torque_level);
  torque_data[4] = 0x00U;
  torque_data[5] = 0x5FU;
  torque_data[6] = (uint8_t)(0x80U | wheel->device_id);
  torque_data[7] = wheel->device_id;

  /* The binding and initialization pair must be adjacent. */
  if (!motion_can_send(MOTOR_CAN_BIND_ID, bind_data, sizeof(bind_data)) ||
      !motion_can_send(MOTOR_CAN_INIT_ID,
                       torque_data,
                       sizeof(torque_data)))
  {
    set_error(MOTOR_CONTROL_ERROR_CAN);
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(80U));

  diameter[0] = wheel->device_id;
  diameter[1] = MOTOR_WHEEL_DIAMETER_COMMAND;
  diameter[2] = (uint8_t)((uint16_t)(25.5f * 100.0f));
  diameter[3] =
      (uint8_t)(((uint16_t)(25.5f * 100.0f)) >> 8U);
  for (index = 0U; index < 3U; ++index)
  {
    if (!motion_can_send(MOTOR_CAN_QUERY_POSITION_ID,
                         diameter,
                         sizeof(diameter)))
    {
      set_error(MOTOR_CONTROL_ERROR_CAN);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
  }

  if (!wait_for_wheel_feedback(wheel, 2500U))
  {
    set_error(MOTOR_CONTROL_ERROR_MOTOR_NOT_FOUND);
    return false;
  }
  return true;
}

static bool initialize_both_wheels(void)
{
  release_both_wheels();
  if (!initialize_wheel(&s_wheels[0]) ||
      !initialize_wheel(&s_wheels[1]) ||
      !configure_wheel(MCU_CFG_LINEAR_SPEED_TENTHS,
                       MCU_CFG_LINEAR_ACCEL_TENTHS) ||
      !wait_for_motor_feedback(MOTOR_CONTROL_ONLINE_TIMEOUT_MS))
  {
    release_both_wheels();
    return false;
  }
  return true;
}

static bool wait_for_gyro_calibration(void)
{
  uint32_t start = HAL_GetTick();

  while (!elapsed_reached(start, MOTOR_CONTROL_GYRO_TIMEOUT_MS))
  {
    if (g_xv7001bb_debug.bias_valid != 0U)
    {
      return true;
    }
    if (g_xv7001bb_debug.bias_state == XV7001BB_BIAS_STATE_FAILED)
    {
      set_error(MOTOR_CONTROL_ERROR_GYRO_CALIBRATION);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
  }
  set_error(MOTOR_CONTROL_ERROR_GYRO_CALIBRATION);
  return false;
}

static bool read_heading(float *heading_deg, float *rate_dps)
{
  uint32_t now = HAL_GetTick();
  uint32_t sequence = g_xv7001bb_debug.integration_count;

  if ((g_xv7001bb_debug.bias_valid == 0U) ||
      (g_xv7001bb_debug.initialized == 0U) ||
      (g_xv7001bb_debug.angle_time_valid == 0U))
  {
    return false;
  }

  if (sequence != s_last_gyro_sequence)
  {
    s_last_gyro_sequence = sequence;
    s_last_heading_tick = now;
    s_last_rate_tick = now;
  }
  if (tick_age(s_last_heading_tick) >
      MOTOR_CONTROL_HEADING_STALE_MS)
  {
    return false;
  }

  *heading_deg = normalize_heading(-g_xv7001bb_debug.angle_deg);
  *rate_dps = -g_xv7001bb_debug.rate_dps;
  g_motor_control_debug.heading_deg = *heading_deg;
  g_motor_control_debug.gyro_rate_saturated =
      (uint8_t)((g_xv7001bb_debug.corrected_raw_rate >=
                 XV7001BB_RATE_RAW_SATURATION) ||
                (g_xv7001bb_debug.corrected_raw_rate <=
                 -XV7001BB_RATE_RAW_SATURATION));
  return true;
}

static bool update_rate_health(float rate_dps)
{
  if (tick_age(s_last_rate_tick) > MOTOR_CONTROL_RATE_STALE_MS)
  {
    s_consecutive_invalid_rate++;
    g_motor_control_debug.rate_invalid_count++;
    if (s_consecutive_invalid_rate >= MOTOR_RATE_INVALID_LIMIT)
    {
      set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
      return false;
    }
    return true;
  }
  s_consecutive_invalid_rate = 0U;

  if ((abs_f32(rate_dps) >= XV7001BB_RATE_DPS_SATURATION) ||
      (g_motor_control_debug.gyro_rate_saturated != 0U))
  {
    s_consecutive_saturated_rate++;
    g_motor_control_debug.rate_saturation_count++;
    if (s_consecutive_saturated_rate >= MOTOR_RATE_SATURATION_LIMIT)
    {
      set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
      return false;
    }
  }
  else
  {
    s_consecutive_saturated_rate = 0U;
  }
  return true;
}

static bool wait_for_heading_settle(void)
{
  uint32_t start = HAL_GetTick();
  uint32_t last_sequence = g_xv7001bb_debug.integration_count;
  uint8_t stable_samples = 0U;

  while (!elapsed_reached(start, MOTOR_HEADING_SETTLE_TIMEOUT_MS))
  {
    float heading;
    float rate;

    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_CONTROL_PERIOD_MS));
    if (g_xv7001bb_debug.integration_count == last_sequence)
    {
      continue;
    }
    last_sequence = g_xv7001bb_debug.integration_count;
    if (!read_heading(&heading, &rate) ||
        !update_rate_health(rate))
    {
      set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
      return false;
    }
    if (abs_f32(rate) <= MOTOR_STATIONARY_RATE_DPS)
    {
      stable_samples++;
      if (stable_samples >= MOTOR_HEADING_SETTLE_SAMPLES)
      {
        return true;
      }
    }
    else
    {
      stable_samples = 0U;
    }
  }

  set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  return false;
}

static bool wait_for_straight_standstill(float *heading_deg, float *rate_dps)
{
  uint32_t start = HAL_GetTick();
  uint32_t last_sequence = g_xv7001bb_debug.integration_count;
  float anchor_heading = 0.0f;
  uint8_t stable_samples = 0U;

  while (!elapsed_reached(start, MOTOR_STRAIGHT_STANDSTILL_TIMEOUT_MS))
  {
    float heading;
    float rate;

    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_CONTROL_PERIOD_MS));
    if (g_xv7001bb_debug.integration_count == last_sequence)
    {
      continue;
    }
    last_sequence = g_xv7001bb_debug.integration_count;
    if (!read_heading(&heading, &rate) ||
        !update_rate_health(rate))
    {
      set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
      return false;
    }
    if (abs_f32(rate) > MOTOR_STATIONARY_RATE_DPS)
    {
      anchor_heading = heading;
      stable_samples = 0U;
      continue;
    }

    if ((stable_samples == 0U) ||
        (abs_f32(normalize_heading(heading - anchor_heading)) >
         MOTOR_STRAIGHT_HEADING_RANGE_DEG))
    {
      anchor_heading = heading;
      stable_samples = 1U;
    }
    else
    {
      stable_samples++;
    }
    if (stable_samples >= MOTOR_STRAIGHT_STANDSTILL_SAMPLES)
    {
      *heading_deg = heading;
      *rate_dps = rate;
      return true;
    }
  }

  set_error(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  return false;
}

static bool abort_motion(uint32_t error)
{
  set_error(error);
  s_motion_active = false;
  s_position_polling_enabled = false;
  g_motor_control_debug.state = MOTOR_CONTROL_STATE_ERROR;
  g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_RELEASING;
  release_both_wheels();
  return false;
}

static bool check_runtime_health(void)
{
  HAL_CAN_StateTypeDef state;

  if (s_external_control_conflict)
  {
    return abort_motion(MOTOR_CONTROL_ERROR_EXTERNAL_CONTROL_CONFLICT);
  }
  if (s_motor_error_seen)
  {
    return abort_motion(MOTOR_CONTROL_ERROR_MOTOR_REPORTED);
  }
  if (!CAN_IsReady())
  {
    return abort_motion(MOTOR_CONTROL_ERROR_CAN);
  }
  state = HAL_CAN_GetState(&hcan);
  if ((state == HAL_CAN_STATE_ERROR) ||
      ((CAN1->ESR & CAN_ESR_BOFF) != 0U))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_CAN);
  }
  if ((!s_wheels[0].heartbeat_seen) ||
      (!s_wheels[1].heartbeat_seen) ||
      (!s_wheels[0].position_seen) ||
      (!s_wheels[1].position_seen))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_MOTOR_NOT_FOUND);
  }
  if ((tick_age(s_wheels[0].heartbeat_tick) >
       MOTOR_CONTROL_FEEDBACK_STALE_MS) ||
      (tick_age(s_wheels[1].heartbeat_tick) >
       MOTOR_CONTROL_FEEDBACK_STALE_MS))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_MOTOR_NOT_FOUND);
  }
  if ((tick_age(s_wheels[0].position_tick) >
       MOTOR_CONTROL_FEEDBACK_STALE_MS) ||
      (tick_age(s_wheels[1].position_tick) >
       MOTOR_CONTROL_FEEDBACK_STALE_MS))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_POSITION_TIMEOUT);
  }
  return true;
}

static float area_direction_sign(float target_heading, float lane_heading)
{
  float difference = abs_f32(normalize_heading(
      target_heading - lane_heading));

  return (difference <= 90.0f) ? 1.0f : -1.0f;
}

static void area_reset(HeadingAreaState_t *area, float leg_length_m)
{
  area->initialized = false;
  area->bypass_slew_once = false;
  area->leg_length_m = leg_length_m;
  area->cumulative_area = 0.0f;
  area->integral_area_error = 0.0f;
  area->previous_travel_m = 0.0f;
  area->previous_signed_error_deg = 0.0f;
  area->previous_area_error = 0.0f;
  area->previous_offset_deg = 0.0f;
  area->previous_elapsed_s = 0.0f;
  area->window_index = 0U;
}

static void area_discard_residual(HeadingAreaState_t *area)
{
  area->initialized = false;
  area->bypass_slew_once = false;
  area->cumulative_area = 0.0f;
  area->integral_area_error = 0.0f;
  area->previous_area_error = 0.0f;
  area->previous_offset_deg = 0.0f;
  area->previous_elapsed_s = 0.0f;
}

static void area_begin_segment(HeadingAreaState_t *area,
                               float actual_heading,
                               float target_heading,
                               float travel_offset_m,
                               float elapsed_s,
                               float direction_sign,
                               bool bypass_slew_once)
{
  area->initialized = true;
  area->bypass_slew_once = bypass_slew_once;
  area->window_index = (uint32_t)(travel_offset_m /
                                  MOTOR_AREA_WINDOW_METERS);
  area->previous_travel_m = travel_offset_m;
  area->previous_signed_error_deg =
      normalize_heading(actual_heading - target_heading) *
      direction_sign;
  area->previous_area_error = -area->cumulative_area;
  area->previous_offset_deg = 0.0f;
  area->previous_elapsed_s =
      elapsed_s - ((float)MOTOR_CONTROL_CONTROL_PERIOD_MS / 1000.0f);
}

static float area_update(HeadingAreaState_t *area,
                         const HeadingAreaTuning_t *tuning,
                         float actual_heading,
                         float target_heading,
                         float total_travel_m,
                         float elapsed_s,
                         float direction_sign)
{
  float signed_error =
      normalize_heading(actual_heading - target_heading) *
      direction_sign;
  float next_window_travel;
  float delta_travel;
  float area_error;
  float previous_integral;
  float proposed_integral;
  float proportional_offset;
  float integral_offset;
  float derivative_offset;
  float offset;
  float remaining_m;
  float closure_offset;
  bool inside_deadband;
  bool smooth_closure = false;
  float output_limit;

  if (!area->initialized)
  {
    area_begin_segment(area,
                       actual_heading,
                       target_heading,
                       total_travel_m,
                       elapsed_s,
                       direction_sign,
                       tuning->lock_segment_offset);
    return 0.0f;
  }
  if (total_travel_m < area->previous_travel_m)
  {
    total_travel_m = area->previous_travel_m;
  }

  next_window_travel =
      (float)(area->window_index + 1U) *
      MOTOR_AREA_WINDOW_METERS;
  while ((total_travel_m > next_window_travel) &&
         (next_window_travel > area->previous_travel_m))
  {
    delta_travel = next_window_travel - area->previous_travel_m;
    area->cumulative_area +=
        0.5f * (area->previous_signed_error_deg + signed_error) *
        delta_travel;
    area->previous_travel_m = next_window_travel;
    area->window_index++;
    next_window_travel += MOTOR_AREA_WINDOW_METERS;
  }

  delta_travel = total_travel_m - area->previous_travel_m;
  if (delta_travel > 0.0f)
  {
    area->cumulative_area +=
        0.5f * (area->previous_signed_error_deg + signed_error) *
        delta_travel;
  }
  area->previous_travel_m = total_travel_m;
  area->previous_signed_error_deg = signed_error;
  if (tuning->cumulative_area_limit > 0.0f)
  {
    area->cumulative_area = clamp_f32(
        area->cumulative_area,
        -tuning->cumulative_area_limit,
        tuning->cumulative_area_limit);
  }

  area_error = -area->cumulative_area;
  inside_deadband =
      abs_f32(area->cumulative_area) <= tuning->area_deadband;
  if (tuning->reset_integral_on_area_crossing &&
      (area->previous_area_error != 0.0f) &&
      ((area_error * area->previous_area_error) < 0.0f))
  {
    area->integral_area_error = 0.0f;
  }
  previous_integral = area->integral_area_error;
  proposed_integral = clamp_f32(
      area->integral_area_error + (area_error * delta_travel),
      -tuning->integral_limit,
      tuning->integral_limit);
  if (!inside_deadband)
  {
    area->integral_area_error = proposed_integral;
  }

  proportional_offset = tuning->error_gain * area_error;
  integral_offset =
      tuning->integral_gain * area->integral_area_error;
  derivative_offset = (delta_travel > 0.000001f)
      ? tuning->derivative_gain *
        ((area_error - area->previous_area_error) / delta_travel)
      : 0.0f;
  area->previous_area_error = area_error;

  offset = inside_deadband
      ? integral_offset + derivative_offset
      : proportional_offset + integral_offset + derivative_offset;

  closure_offset = 0.0f;
  if (tuning->use_remaining_distance_closure)
  {
    remaining_m =
        (area->leg_length_m > 0.0f)
            ? area->leg_length_m - total_travel_m
            : MOTOR_AREA_WINDOW_METERS;
    if (remaining_m < MOTOR_AREA_MIN_REMAINING_M)
    {
      remaining_m = MOTOR_AREA_MIN_REMAINING_M;
    }
    closure_offset = clamp_f32(
        -area->cumulative_area / remaining_m,
        -tuning->closure_heading_limit_deg,
        tuning->closure_heading_limit_deg);
    smooth_closure =
        (!inside_deadband) &&
        (abs_f32(closure_offset) > abs_f32(offset));
    if (smooth_closure)
    {
      offset = closure_offset;
    }
  }
  output_limit = smooth_closure
      ? tuning->closure_heading_limit_deg
      : tuning->normal_heading_limit_deg;

  if ((!inside_deadband) &&
      (abs_f32(offset) > output_limit) &&
      ((area_error * offset) > 0.0f))
  {
    area->integral_area_error = previous_integral;
    integral_offset =
        tuning->integral_gain * area->integral_area_error;
    offset = proportional_offset + integral_offset + derivative_offset;
    if (smooth_closure &&
        (abs_f32(closure_offset) > abs_f32(offset)))
    {
      offset = closure_offset;
    }
    g_motor_control_debug.area_saturation_count++;
  }

  offset = clamp_f32(offset, -output_limit, output_limit);
  if (area->bypass_slew_once)
  {
    area->bypass_slew_once = false;
  }
  else if ((elapsed_s > area->previous_elapsed_s) &&
      (elapsed_s - area->previous_elapsed_s <= 0.2f))
  {
    float maximum_delta =
        tuning->heading_slew_dps *
        (elapsed_s - area->previous_elapsed_s);
    offset = clamp_f32(offset,
                       area->previous_offset_deg - maximum_delta,
                       area->previous_offset_deg + maximum_delta);
  }
  area->previous_elapsed_s = elapsed_s;
  area->previous_offset_deg = offset;

  g_motor_control_debug.heading_area_deg_meters =
      area->cumulative_area;
  g_motor_control_plot_debug.heading_area_deg_meters =
      area->cumulative_area;
  g_motor_control_debug.area_integral_deg_meters_squared =
      area->integral_area_error;
  g_motor_control_debug.area_heading_offset_deg =
      offset * direction_sign;
  g_motor_control_debug.area_window_index = area->window_index;
  return offset * direction_sign;
}

static float straight_kp(const StraightTuning_t *tuning)
{
  float low_speed_ratio = clamp_f32(
      (MOTOR_HEADING_HIGH_SPEED_MPS - MCU_CFG_LINEAR_SPEED_MPS) /
      (MOTOR_HEADING_HIGH_SPEED_MPS - MOTOR_HEADING_LOW_SPEED_MPS),
      0.0f,
      1.0f);

  return tuning->high_speed_kp +
         ((tuning->low_speed_kp -
           tuning->high_speed_kp) * low_speed_ratio);
}

static bool send_relative_move(uint32_t speed_tenths,
                               uint32_t acceleration_tenths,
                               int32_t left_command,
                               int32_t right_command,
                               bool straight_standstill,
                               float *standstill_heading_deg,
                               float *standstill_rate_dps)
{
  int32_t left_start;
  int32_t right_start;
  bool positions_fresh;

  release_both_wheels();
  vTaskDelay(pdMS_TO_TICKS(10U));
  if (!check_runtime_health())
  {
    return false;
  }
  positions_fresh =
      (tick_age(s_wheels[0].position_tick) <=
       (2U * MOTOR_CONTROL_POSITION_POLL_MS)) &&
      (tick_age(s_wheels[1].position_tick) <=
       (2U * MOTOR_CONTROL_POSITION_POLL_MS));
  if (positions_fresh)
  {
    left_start = s_wheels[0].position;
    right_start = s_wheels[1].position;
  }
  else if (!query_position(&s_wheels[0], &left_start) ||
           !query_position(&s_wheels[1], &right_start))
  {
    release_both_wheels();
    return false;
  }
  if (straight_standstill &&
      !wait_for_straight_standstill(standstill_heading_deg,
                                    standstill_rate_dps))
  {
    release_both_wheels();
    return false;
  }
  if (!configure_wheel_for_motion(speed_tenths, acceleration_tenths) ||
      !enable_both_wheels())
  {
    return abort_motion(MOTOR_CONTROL_ERROR_CAN);
  }

  s_wheels[0].start_position = left_start;
  s_wheels[1].start_position = right_start;
  s_wheels[0].target_position =
      s_wheels[0].start_position + left_command;
  s_wheels[1].target_position =
      s_wheels[1].start_position + right_command;
  s_wheels[0].completion_at_start = s_wheels[0].completion_sequence;
  s_wheels[1].completion_at_start = s_wheels[1].completion_sequence;

  g_motor_control_debug.left_start_position =
      s_wheels[0].start_position;
  g_motor_control_debug.right_start_position =
      s_wheels[1].start_position;
  g_motor_control_debug.left_target_position =
      s_wheels[0].target_position;
  g_motor_control_debug.right_target_position =
      s_wheels[1].target_position;

  s_motion_active = true;
  if (!send_target_pair_once(left_command, right_command))
  {
    s_motion_active = false;
    release_both_wheels();
    return abort_motion(MOTOR_CONTROL_ERROR_CAN);
  }
  return true;
}

static bool wheel_reached_minimum_travel(const MotorWheel_t *wheel)
{
  int32_t expected =
      abs_i32(wheel->target_position - wheel->start_position);

  if (expected <= 0)
  {
    return true;
  }
  return
      ((uint32_t)abs_i32(wheel->position - wheel->start_position) *
       100U) >=
      ((uint32_t)expected * MOTOR_ARRIVAL_PROGRESS_PERCENT);
}

static bool wait_for_both_arrival(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  uint32_t progress_tick = start;
  int32_t previous_left = s_wheels[0].position;
  int32_t previous_right = s_wheels[1].position;
  int32_t previous_left_remaining = s_wheels[0].remaining;
  int32_t previous_right_remaining = s_wheels[1].remaining;
  uint32_t previous_left_position_sequence =
      s_wheels[0].position_sequence;
  uint32_t previous_right_position_sequence =
      s_wheels[1].position_sequence;
  uint8_t stable_reads = 0U;
  uint8_t stopped_reads = 0U;
  uint8_t stationary_position_reads = 0U;
  bool motion_detected = false;

  while (!elapsed_reached(start, timeout_ms))
  {
    if (!check_runtime_health())
    {
      return false;
    }

    if ((s_wheels[0].position != s_wheels[0].start_position) ||
        (s_wheels[1].position != s_wheels[1].start_position) ||
        (s_wheels[0].remaining != 0) ||
        (s_wheels[1].remaining != 0))
    {
      motion_detected = true;
    }
    if ((s_wheels[0].position != previous_left) ||
        (s_wheels[1].position != previous_right) ||
        (s_wheels[0].remaining != previous_left_remaining) ||
        (s_wheels[1].remaining != previous_right_remaining))
    {
      previous_left = s_wheels[0].position;
      previous_right = s_wheels[1].position;
      previous_left_remaining = s_wheels[0].remaining;
      previous_right_remaining = s_wheels[1].remaining;
      progress_tick = HAL_GetTick();
      previous_left_position_sequence =
          s_wheels[0].position_sequence;
      previous_right_position_sequence =
          s_wheels[1].position_sequence;
      stationary_position_reads = 0U;
    }
    else if (motion_detected &&
             (tick_age(s_wheels[0].position_tick) <=
              (2U * MOTOR_CONTROL_POSITION_POLL_MS)) &&
             (tick_age(s_wheels[1].position_tick) <=
              (2U * MOTOR_CONTROL_POSITION_POLL_MS)) &&
             wheel_reached_minimum_travel(&s_wheels[0]) &&
             wheel_reached_minimum_travel(&s_wheels[1]))
    {
      if ((s_wheels[0].position_sequence !=
           previous_left_position_sequence) &&
          (s_wheels[1].position_sequence !=
           previous_right_position_sequence))
      {
        previous_left_position_sequence =
            s_wheels[0].position_sequence;
        previous_right_position_sequence =
            s_wheels[1].position_sequence;
        stationary_position_reads++;
        if (stationary_position_reads >= MOTOR_SETTLE_READS)
        {
          s_motion_active = false;
          return true;
        }
      }
    }

    if (motion_detected &&
        (abs_i32(s_wheels[0].position -
                 s_wheels[0].target_position) <=
         MCU_CFG_POSITION_TOLERANCE) &&
        (abs_i32(s_wheels[1].position -
                 s_wheels[1].target_position) <=
         MCU_CFG_POSITION_TOLERANCE))
    {
      stable_reads++;
      if (stable_reads >= MOTOR_SETTLE_READS)
      {
        s_motion_active = false;
        return true;
      }
    }
    else
    {
      stable_reads = 0U;
    }

    if ((s_wheels[0].completion_sequence !=
         s_wheels[0].completion_at_start) &&
        (s_wheels[1].completion_sequence !=
         s_wheels[1].completion_at_start))
    {
      vTaskDelay(pdMS_TO_TICKS(MOTOR_COMPLETION_SETTLE_MS));
      s_motion_active = false;
      return true;
    }

    if (motion_detected &&
        ((tick_age(s_wheels[0].remaining_tick) <=
          MOTOR_CONTROL_FEEDBACK_STALE_MS) &&
         (s_wheels[0].remaining == 0) &&
         (tick_age(s_wheels[1].remaining_tick) <=
          MOTOR_CONTROL_FEEDBACK_STALE_MS) &&
         (s_wheels[1].remaining == 0)) &&
        wheel_reached_minimum_travel(&s_wheels[0]) &&
        wheel_reached_minimum_travel(&s_wheels[1]))
    {
      stopped_reads++;
      if (stopped_reads >= MOTOR_SETTLE_READS)
      {
        s_motion_active = false;
        return true;
      }
    }
    else
    {
      stopped_reads = 0U;
    }

    if (elapsed_reached(progress_tick, MOTOR_CONTROL_STALL_TIMEOUT_MS))
    {
      g_motor_control_debug.stall_count++;
      return abort_motion(MOTOR_CONTROL_ERROR_STALLED);
    }
    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_CONTROL_PERIOD_MS));
  }

  return abort_motion(MOTOR_CONTROL_ERROR_TARGET_TIMEOUT);
}

static bool run_straight(float distance_m,
                         float target_heading,
                         float travel_offset_m,
                         float task_elapsed_s,
                         HeadingAreaState_t *area,
                         const HeadingAreaTuning_t *area_tuning,
                         const StraightTuning_t *straight_tuning,
                         float area_reference_heading,
                         float nominal_heading_trim_deg)
{
  float heading;
  float rate;
  float filtered_rate = 0.0f;
  bool has_filtered_rate = false;
  float integral = 0.0f;
  float previous_error = 0.0f;
  float commanded_correction = 0.0f;
  float heading_area_offset;
  float fixed_leg_area_offset = 0.0f;
  bool has_fixed_leg_area_offset = false;
  float error;
  float correction;
  float proposed_integral;
  float raw_correction;
  float correction_limit =
      MCU_CFG_LINEAR_SPEED_MPS *
      ((float)MCU_CFG_CORRECTION_LIMIT_PERCENT / 100.0f);
  float minimum_speed =
      (MCU_CFG_LINEAR_SPEED_MPS * 0.1f > 0.0005f)
          ? MCU_CFG_LINEAR_SPEED_MPS * 0.1f
          : 0.0005f;
  float direction_sign;
  float center_travel_mm;
  float area_travel_m;
  float left_vehicle_delta_mm;
  float right_vehicle_delta_mm;
  float pose_previous_center_mm = 0.0f;
  float pose_previous_heading_deg;
  float last_heading_deg;
  uint32_t left_speed_tenths = 0U;
  uint32_t right_speed_tenths = 0U;
  uint32_t last_left_speed_tenths = 0U;
  uint32_t last_right_speed_tenths = 0U;
  uint32_t start;
  int32_t left_command;
  int32_t right_command;

  direction_sign =
      area_direction_sign(target_heading, area_reference_heading);

  left_command = round_to_i32(
      distance_m * 10000.0f *
      (1.0f / MCU_CFG_DISTANCE_SCALE) *
      MOTOR_CONTROL_LEFT_DIRECTION_SIGN);
  right_command = round_to_i32(
      distance_m * 10000.0f *
      (1.0f / MCU_CFG_DISTANCE_SCALE) *
      MOTOR_CONTROL_RIGHT_DIRECTION_SIGN);

  if (!send_relative_move(MCU_CFG_LINEAR_SPEED_TENTHS,
                          MCU_CFG_LINEAR_ACCEL_TENTHS,
                          left_command,
                          right_command,
                          true,
                          &heading,
                          &rate))
  {
    return false;
  }
  area_begin_segment(area,
                     heading,
                     target_heading,
                     travel_offset_m,
                     task_elapsed_s,
                     direction_sign,
                     area_tuning->lock_segment_offset);
  pose_previous_heading_deg = heading;
  start = HAL_GetTick();
  s_last_heading_control_tick = start;
  vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_CONTROL_PERIOD_MS));

  while (!elapsed_reached(start, MOTOR_CONTROL_MOVE_TIMEOUT_MS))
  {
    float now_s =
        (float)(HAL_GetTick() - start) / 1000.0f;
    float dt_seconds =
        (float)(HAL_GetTick() - s_last_heading_control_tick) /
        1000.0f;

    if (!read_heading(&heading, &rate))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
    }
    if (!update_rate_health(rate))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
    }

    left_vehicle_delta_mm =
        (float)(s_wheels[0].position -
                s_wheels[0].start_position) *
        (float)s_wheels[0].direction_sign / 10.0f;
    right_vehicle_delta_mm =
        (float)(s_wheels[1].position -
                s_wheels[1].start_position) *
        (float)s_wheels[1].direction_sign / 10.0f;
    center_travel_mm =
        0.5f * (left_vehicle_delta_mm + right_vehicle_delta_mm);
    integrate_pose_step(pose_previous_center_mm,
                        center_travel_mm,
                        pose_previous_heading_deg,
                        heading);
    pose_previous_center_mm = center_travel_mm;
    pose_previous_heading_deg = heading;
    /*
     * Area accumulation uses cumulative path length, not vehicle-forward
     * displacement.  During a return leg the signed wheel displacement is
     * negative; passing it here resets the accumulated area on every control
     * cycle and disables the area loop for that leg.
     */
    area_travel_m =
        travel_offset_m + (abs_f32(center_travel_mm) / 1000.0f);
    g_motor_control_debug.area_straight_travel_m = area_travel_m;
    g_motor_control_plot_debug.area_straight_travel_m =
        area_travel_m;

    heading_area_offset = area_update(
        area,
        area_tuning,
        heading,
        target_heading,
        area_travel_m,
        task_elapsed_s + now_s,
        direction_sign);
    if (area_tuning->lock_segment_offset)
    {
      if (!has_fixed_leg_area_offset)
      {
        fixed_leg_area_offset = heading_area_offset;
        has_fixed_leg_area_offset = true;
      }
      else
      {
        heading_area_offset = fixed_leg_area_offset;
      }
    }
    g_motor_control_debug.area_heading_offset_deg = heading_area_offset;
    error = normalize_heading(
        target_heading +
        (nominal_heading_trim_deg * direction_sign) +
        heading_area_offset -
        heading);
    g_motor_control_debug.heading_error_deg = error;
    if (abs_f32(error) >
        g_motor_control_debug.maximum_heading_error_deg)
    {
      g_motor_control_debug.maximum_heading_error_deg = abs_f32(error);
    }
    if (dt_seconds > 0.2f)
    {
      dt_seconds = 0.2f;
    }
    s_last_heading_control_tick = HAL_GetTick();

    filtered_rate = has_filtered_rate
        ? filtered_rate +
          (MOTOR_HEADING_RATE_FILTER_ALPHA * (rate - filtered_rate))
        : rate;
    has_filtered_rate = true;

    if (straight_tuning->reset_integral_on_sign_change &&
        (previous_error != 0.0f) &&
        ((error * previous_error) < 0.0f))
    {
      integral = 0.0f;
    }
    proposed_integral = integral;
    if (abs_f32(error) <= straight_tuning->integral_band_deg)
    {
      proposed_integral = clamp_f32(
          integral + (error * dt_seconds),
          -straight_tuning->integral_limit,
          straight_tuning->integral_limit);
    }
    raw_correction =
        (error * straight_kp(straight_tuning)) +
        (proposed_integral * straight_tuning->integral_gain) -
        (filtered_rate * straight_tuning->rate_gain);
    if ((abs_f32(raw_correction) >= correction_limit * 0.98f) &&
        ((error * raw_correction) > 0.0f))
    {
      g_motor_control_debug.correction_saturation_count++;
      raw_correction =
          (error * straight_kp(straight_tuning)) +
          (integral * straight_tuning->integral_gain) -
          (filtered_rate * straight_tuning->rate_gain);
    }
    else
    {
      integral = proposed_integral;
    }
    previous_error = error;
    correction =
        clamp_f32(raw_correction, -correction_limit, correction_limit);
    {
      float maximum_change =
          MCU_CFG_LINEAR_ACCEL_MPS2 * dt_seconds;
      correction = clamp_f32(
          correction,
          commanded_correction - maximum_change,
          commanded_correction + maximum_change);
    }
    commanded_correction = correction;

    left_speed_tenths = speed_to_tenths(
        MCU_CFG_LINEAR_SPEED_MPS - correction);
    right_speed_tenths = speed_to_tenths(
        MCU_CFG_LINEAR_SPEED_MPS + correction);
    if ((MCU_CFG_LINEAR_SPEED_MPS - correction) < minimum_speed)
    {
      left_speed_tenths = speed_to_tenths(minimum_speed);
    }
    if ((MCU_CFG_LINEAR_SPEED_MPS + correction) < minimum_speed)
    {
      right_speed_tenths = speed_to_tenths(minimum_speed);
    }

    {
      uint8_t speed_data[5] = {0U};

      if (left_speed_tenths != last_left_speed_tenths)
      {
        write_u32_le(speed_data, left_speed_tenths);
        speed_data[4] = s_wheels[0].device_id;
        if (!motion_can_send(MOTOR_CAN_SET_SPEED_ID,
                             speed_data,
                             sizeof(speed_data)))
        {
          return abort_motion(MOTOR_CONTROL_ERROR_CAN);
        }
        last_left_speed_tenths = left_speed_tenths;
      }
      if (right_speed_tenths != last_right_speed_tenths)
      {
        write_u32_le(speed_data, right_speed_tenths);
        speed_data[4] = s_wheels[1].device_id;
        if (!motion_can_send(MOTOR_CAN_SET_SPEED_ID,
                             speed_data,
                             sizeof(speed_data)))
        {
          return abort_motion(MOTOR_CONTROL_ERROR_CAN);
        }
        last_right_speed_tenths = right_speed_tenths;
      }
    }

    g_motor_control_debug.heading_integral_deg_seconds = integral;
    g_motor_control_debug.filtered_rate_dps = filtered_rate;
    g_motor_control_debug.commanded_correction_mps =
        commanded_correction;
    g_motor_control_debug.last_left_speed_tenths =
        (int32_t)left_speed_tenths;
    g_motor_control_debug.last_right_speed_tenths =
        (int32_t)right_speed_tenths;
    g_motor_control_debug.control_updates++;

    if (!check_runtime_health())
    {
      return false;
    }

    if (((abs_i32(s_wheels[0].position -
                  s_wheels[0].target_position) <=
          MCU_CFG_POSITION_TOLERANCE) &&
         (abs_i32(s_wheels[1].position -
                  s_wheels[1].target_position) <=
          MCU_CFG_POSITION_TOLERANCE)) ||
        (((s_wheels[0].completion_sequence !=
           s_wheels[0].completion_at_start) &&
          (s_wheels[1].completion_sequence !=
           s_wheels[1].completion_at_start)) &&
         wheel_reached_minimum_travel(&s_wheels[0]) &&
         wheel_reached_minimum_travel(&s_wheels[1])))
    {
      s_motion_active = false;
      vTaskDelay(pdMS_TO_TICKS(MOTOR_COMPLETION_SETTLE_MS));
      (void)request_position_now(&s_wheels[0]);
      (void)request_position_now(&s_wheels[1]);
      vTaskDelay(pdMS_TO_TICKS(20U));
      if (!wait_for_straight_standstill(&last_heading_deg, &rate))
      {
        return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
      }
      left_vehicle_delta_mm =
          (float)(s_wheels[0].position -
                  s_wheels[0].start_position) *
          (float)s_wheels[0].direction_sign / 10.0f;
      right_vehicle_delta_mm =
          (float)(s_wheels[1].position -
                  s_wheels[1].start_position) *
          (float)s_wheels[1].direction_sign / 10.0f;
      center_travel_mm =
          0.5f * (left_vehicle_delta_mm + right_vehicle_delta_mm);
      integrate_pose_step(pose_previous_center_mm,
                          center_travel_mm,
                          pose_previous_heading_deg,
                          last_heading_deg);
      area_travel_m =
          travel_offset_m + (abs_f32(center_travel_mm) / 1000.0f);
      g_motor_control_debug.area_straight_travel_m = area_travel_m;
      g_motor_control_plot_debug.area_straight_travel_m =
          area_travel_m;
      (void)area_update(
          area,
          area_tuning,
          last_heading_deg,
          target_heading,
          area_travel_m,
          task_elapsed_s + ((float)(HAL_GetTick() - start) / 1000.0f),
          direction_sign);
      error = normalize_heading(target_heading - last_heading_deg);
      g_motor_control_debug.heading_error_deg = error;
      if (abs_f32(error) >
          g_motor_control_debug.maximum_heading_error_deg)
      {
        g_motor_control_debug.maximum_heading_error_deg = abs_f32(error);
      }
      return true;
    }

    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_CONTROL_PERIOD_MS));
  }

  return abort_motion(MOTOR_CONTROL_ERROR_TARGET_TIMEOUT);
}

static bool turn_to_heading(float target_heading,
                            float tolerance_deg,
                            uint8_t correction_limit,
                            bool enforce_intermediate_progress)
{
  uint8_t iteration;
  float previous_error_magnitude = 3.40282347e+38f;

  for (iteration = 0U; iteration < correction_limit; ++iteration)
  {
    float heading;
    float rate;
    float error;
    float direction;
    float wheel_travel_mm;
    int32_t left_command;
    int32_t right_command;

    if (!wait_for_heading_settle() ||
        !read_heading(&heading, &rate) ||
        !update_rate_health(rate))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
    }
    error = normalize_heading(target_heading - heading);
    g_motor_control_debug.heading_error_deg = error;
    if (abs_f32(error) <= tolerance_deg)
    {
      return true;
    }
    if (abs_f32(error) > MOTOR_CONTROL_MAX_TURN_TRIM_DEG)
    {
      return abort_motion(MOTOR_CONTROL_ERROR_RANGE);
    }
    if (enforce_intermediate_progress &&
        (iteration > 0U) &&
        (abs_f32(error) > (previous_error_magnitude * 0.9f)))
    {
      return true;
    }
    previous_error_magnitude = abs_f32(error);

    direction = (error > 0.0f) ? -1.0f : 1.0f;
    wheel_travel_mm =
        abs_f32(error) * MOTOR_TURN_WHEEL_MM_PER_DEG;
    left_command = round_to_i32(
        direction * wheel_travel_mm * 10.0f *
        MOTOR_CONTROL_LEFT_DIRECTION_SIGN);
    right_command = round_to_i32(
        -direction * wheel_travel_mm * 10.0f *
        MOTOR_CONTROL_RIGHT_DIRECTION_SIGN);
    if ((abs_i32(left_command) < 1) ||
        (abs_i32(right_command) < 1))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_RANGE);
    }

    if (!send_relative_move(
            turn_speed_tenths(),
            turn_acceleration_tenths(),
            left_command,
            right_command,
            false,
            NULL,
            NULL) ||
        !wait_for_both_arrival(MOTOR_CONTROL_MOVE_TIMEOUT_MS))
    {
      return false;
    }
  }

  {
    float heading;
    float rate;

    if (!read_heading(&heading, &rate))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
    }
    /*
     * Match Gyroscope_WFM: reaching the correction-attempt limit with a
     * small residual is a handoff condition, not a task failure. The next
     * straight's heading-area loop will continue trimming it. An initial
     * residual above MOTOR_CONTROL_MAX_TURN_TRIM_DEG is still rejected
     * inside the loop above.
     */
    g_motor_control_debug.heading_error_deg =
        normalize_heading(target_heading - heading);
  }
  return true;
}

static bool run_turn(float relative_angle_deg,
                     float target_heading,
                     float tolerance_deg)
{
  int32_t pose_left_start;
  int32_t pose_right_start;
  float pose_heading_start;
  float pose_rate_start;
  bool completed;
  float direction =
      (relative_angle_deg > 0.0f) ? -1.0f : 1.0f;
  float wheel_travel_mm =
      abs_f32(relative_angle_deg) * MOTOR_TURN_WHEEL_MM_PER_DEG;
  int32_t left_command = round_to_i32(
      direction * wheel_travel_mm * 10.0f *
      MOTOR_CONTROL_LEFT_DIRECTION_SIGN);
  int32_t right_command = round_to_i32(
      -direction * wheel_travel_mm * 10.0f *
      MOTOR_CONTROL_RIGHT_DIRECTION_SIGN);

  if (!read_heading(&pose_heading_start, &pose_rate_start) ||
      !update_rate_health(pose_rate_start))
  {
    return false;
  }
  pose_left_start = s_wheels[0].position;
  pose_right_start = s_wheels[1].position;

  if (!send_relative_move(
          turn_speed_tenths(),
          turn_acceleration_tenths(),
          left_command,
          right_command,
          false,
          NULL,
          NULL) ||
      !wait_for_both_arrival(MOTOR_CONTROL_MOVE_TIMEOUT_MS))
  {
    return false;
  }

  if (MCU_CFG_TURN_GYRO_CORRECTION == 0U)
  {
    completed = true;
  }
  else
  {
    completed = turn_to_heading(
        target_heading,
        (tolerance_deg <= MOTOR_CONTROL_HEADING_TOLERANCE_DEG)
            ? MOTOR_CONTROL_HEADING_TOLERANCE_DEG
            : tolerance_deg,
        (tolerance_deg <= MOTOR_CONTROL_HEADING_TOLERANCE_DEG)
            ? 12U
            : 2U,
        tolerance_deg > MOTOR_CONTROL_HEADING_TOLERANCE_DEG);
  }

  if (!completed)
  {
    return false;
  }
  {
    int32_t pose_left_end;
    int32_t pose_right_end;
    float pose_heading_end;
    float pose_rate_end;
    float pose_left_delta_mm;
    float pose_right_delta_mm;
    float pose_center_delta_mm;

    if (!read_heading(&pose_heading_end, &pose_rate_end) ||
        !update_rate_health(pose_rate_end))
    {
      return false;
    }
    pose_left_end = s_wheels[0].position;
    pose_right_end = s_wheels[1].position;
    pose_left_delta_mm =
        (float)(pose_left_end - pose_left_start) *
        (float)s_wheels[0].direction_sign / 10.0f;
    pose_right_delta_mm =
        (float)(pose_right_end - pose_right_start) *
        (float)s_wheels[1].direction_sign / 10.0f;
    pose_center_delta_mm =
        0.5f * (pose_left_delta_mm + pose_right_delta_mm);
    integrate_pose_step(0.0f,
                        pose_center_delta_mm,
                        pose_heading_start,
                        pose_heading_end);
  }
  return true;
}

#if MCU_CFG_ROUTE_MODE == MOTOR_CONTROL_ROUTE_BACK_AND_FORTH
static bool run_back_and_forth(void)
{
  uint32_t start_tick = HAL_GetTick();
  float initial_heading;
  float rate;
  float lane_heading;
  float reference_heading;
  uint32_t round;

  if (!read_heading(&initial_heading, &rate) ||
      !update_rate_health(rate))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  }
  lane_heading =
      normalize_heading(initial_heading + MCU_CFG_HEADING_CAL_DEG);
  reference_heading = lane_heading;
  g_motor_control_debug.lane_heading_deg = lane_heading;
  g_motor_control_debug.reference_heading_deg = reference_heading;
  s_pose_x_mm = 0.0f;
  s_pose_y_mm = 0.0f;
  g_motor_control_debug.pose_x_mm = 0.0f;
  g_motor_control_debug.pose_y_mm = 0.0f;
  g_motor_control_debug.cross_track_mm = 0.0f;
  area_reset(&s_back_and_forth_area,
             MCU_CFG_LEG_DISTANCE_M *
             (float)MCU_CFG_ROUND_TRIPS * 2.0f);
  g_motor_control_debug.area_straight_travel_m = 0.0f;

  for (round = 1U; round <= MCU_CFG_ROUND_TRIPS; ++round)
  {
    float elapsed_s =
        (float)(HAL_GetTick() - start_tick) / 1000.0f;

    /*
     * Each round trip is a fresh correction cycle.  Clear unconverged area
     * state while preserving cumulative travel so one round cannot bias the
     * heading offset used by every following round.
     */
    area_discard_residual(&s_back_and_forth_area);
    g_motor_control_debug.round = round;
    g_motor_control_debug.reference_heading_deg = reference_heading;
    g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_OUTBOUND;
    if (!run_straight(MCU_CFG_LEG_DISTANCE_M,
                      reference_heading,
                      s_back_and_forth_area.previous_travel_m,
                      elapsed_s,
                      &s_back_and_forth_area,
                      &s_back_and_forth_area_tuning,
                      &s_back_and_forth_straight_tuning,
                      lane_heading,
                      0.0f))
    {
      return false;
    }
    reference_heading =
        normalize_heading(reference_heading + 180.0f);
    g_motor_control_debug.reference_heading_deg = reference_heading;
    g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_FAR_TURN;
    if (!run_turn(180.0f,
                  reference_heading,
                  MOTOR_CONTROL_HANDOFF_TOLERANCE_DEG))
    {
      return false;
    }

    elapsed_s =
        (float)(HAL_GetTick() - start_tick) / 1000.0f;
    g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_RETURN;
    if (!run_straight(MCU_CFG_LEG_DISTANCE_M,
                      reference_heading,
                      s_back_and_forth_area.previous_travel_m,
                      elapsed_s,
                      &s_back_and_forth_area,
                      &s_back_and_forth_area_tuning,
                      &s_back_and_forth_straight_tuning,
                      lane_heading,
                      0.0f))
    {
      return false;
    }
    if (round < MCU_CFG_ROUND_TRIPS)
    {
      reference_heading =
          normalize_heading(reference_heading + 180.0f);
      g_motor_control_debug.reference_heading_deg = reference_heading;
      g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_START_TURN;
      if (!run_turn(-180.0f,
                    reference_heading,
                    MOTOR_CONTROL_HANDOFF_TOLERANCE_DEG))
      {
        return false;
      }
    }
  }

  g_motor_control_debug.phase =
      MOTOR_CONTROL_PHASE_FINAL_RETURN_TO_HEADING;
  if (!run_turn(-180.0f,
                lane_heading,
                MOTOR_CONTROL_HEADING_TOLERANCE_DEG))
  {
    return false;
  }

  {
    float heading;
    float final_error;

    if (!read_heading(&heading, &rate))
    {
      return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
    }
    final_error = normalize_heading(lane_heading - heading);
    g_motor_control_debug.final_heading_error_deg = final_error;
    g_motor_control_debug.heading_error_deg = final_error;
    g_motor_control_debug.final_endpoint_distance_mm =
        sqrtf((s_pose_x_mm * s_pose_x_mm) +
              (s_pose_y_mm * s_pose_y_mm));
  }
  return true;
}

#else

static bool run_turn_to_absolute_heading(float target_heading,
                                         float tolerance_deg)
{
  float heading;
  float rate;

  if (!read_heading(&heading, &rate) ||
      !update_rate_health(rate))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  }

  /*
   * The main position-mode rotation starts from the measured heading, not
   * from an assumed exact 90-degree predecessor. The gyro trim still uses
   * the same absolute target, so a parking residual cannot be carried into
   * the following edge.
   */
  return run_turn(normalize_heading(target_heading - heading),
                  target_heading,
                  tolerance_deg);
}

static float square_world_axis_heading_bias(float lateral_offset_mm_per_lap,
                                            float side_m)
{
  float lateral_ratio =
      lateral_offset_mm_per_lap / (2.0f * side_m * 1000.0f);

  /* The configured offsets are below one millimetre per metre. */
  return lateral_ratio * 57.2957795f;
}

static bool run_square(void)
{
  uint32_t start_tick = HAL_GetTick();
  float initial_heading;
  float rate;
  float lane_heading;
  float reference_heading;
  float north_south_reference_heading;
  float east_west_reference_heading;
  float north_south_nominal_trim_deg;
  float east_west_nominal_trim_deg;
  float pair_travel_m;
  float north_south_travel_m = 0.0f;
  float east_west_travel_m = 0.0f;
  float side_m = MCU_CFG_LEG_DISTANCE_M;
  uint32_t lap;
  uint32_t edge;

  if ((side_m <= 0.0f) ||
      !read_heading(&initial_heading, &rate) ||
      !update_rate_health(rate))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  }
  lane_heading =
      normalize_heading(initial_heading + MCU_CFG_HEADING_CAL_DEG);
  reference_heading = lane_heading;
  north_south_reference_heading = lane_heading;
  east_west_reference_heading =
      normalize_heading(lane_heading - 90.0f);
  north_south_nominal_trim_deg =
      square_world_axis_heading_bias(
          MOTOR_SQUARE_WORLD_RIGHT_MM_PER_LAP,
          side_m);
  east_west_nominal_trim_deg =
      -square_world_axis_heading_bias(
          MOTOR_SQUARE_WORLD_DOWN_MM_PER_LAP,
          side_m);
  pair_travel_m =
      side_m * (float)MCU_CFG_ROUND_TRIPS * 2.0f;
  area_reset(&s_square_north_south_area, pair_travel_m);
  area_reset(&s_square_east_west_area, pair_travel_m);
  g_motor_control_debug.lane_heading_deg = lane_heading;
  g_motor_control_debug.reference_heading_deg = lane_heading;
  s_pose_x_mm = 0.0f;
  s_pose_y_mm = 0.0f;
  g_motor_control_debug.pose_x_mm = 0.0f;
  g_motor_control_debug.pose_y_mm = 0.0f;
  g_motor_control_debug.cross_track_mm = 0.0f;
  g_motor_control_debug.area_straight_travel_m = 0.0f;

  for (lap = 1U; lap <= MCU_CFG_ROUND_TRIPS; ++lap)
  {
    for (edge = 1U; edge <= 4U; ++edge)
    {
      reference_heading = normalize_heading(
          lane_heading - (90.0f * (float)(edge - 1U)));
      bool uses_north_south = (edge == 1U) || (edge == 3U);
      HeadingAreaState_t *area = uses_north_south
          ? &s_square_north_south_area
          : &s_square_east_west_area;
      float area_reference_heading = uses_north_south
          ? north_south_reference_heading
          : east_west_reference_heading;
      float area_travel_m = uses_north_south
          ? north_south_travel_m
          : east_west_travel_m;
      float nominal_trim_deg = uses_north_south
          ? north_south_nominal_trim_deg
          : east_west_nominal_trim_deg;
      float elapsed_s =
          (float)(HAL_GetTick() - start_tick) / 1000.0f;

      g_motor_control_debug.round = lap;
      g_motor_control_debug.reference_heading_deg = reference_heading;
      g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_SQUARE_EDGE;
      if (!run_straight(side_m,
                        reference_heading,
                        area_travel_m,
                        elapsed_s,
                        area,
                        &s_square_area_tuning,
                        &s_square_straight_tuning,
                        area_reference_heading,
                        nominal_trim_deg))
      {
        return false;
      }
      if (uses_north_south)
      {
        north_south_travel_m += side_m;
      }
      else
      {
        east_west_travel_m += side_m;
      }
      {
        float turn_target_heading = normalize_heading(
            lane_heading - (90.0f * (float)edge));
        reference_heading = turn_target_heading;
        g_motor_control_debug.reference_heading_deg =
            turn_target_heading;
        g_motor_control_debug.phase =
            MOTOR_CONTROL_PHASE_SQUARE_TURN;
        if (!run_turn_to_absolute_heading(
                turn_target_heading,
                MOTOR_CONTROL_HEADING_TOLERANCE_DEG))
        {
          return false;
        }
      }
    }
  }

  if (!read_heading(&initial_heading, &rate) ||
      !update_rate_health(rate))
  {
    return abort_motion(MOTOR_CONTROL_ERROR_GYRO_INVALID);
  }
  g_motor_control_debug.final_heading_error_deg =
      normalize_heading(lane_heading - initial_heading);
  g_motor_control_debug.heading_error_deg =
      g_motor_control_debug.final_heading_error_deg;
  g_motor_control_debug.final_endpoint_distance_mm =
      sqrtf((s_pose_x_mm * s_pose_x_mm) +
            (s_pose_y_mm * s_pose_y_mm));
  return true;
}

#endif

static bool run_selected_route(void)
{
#if MCU_CFG_ROUTE_MODE == MOTOR_CONTROL_ROUTE_SQUARE
  return run_square();
#else
  return run_back_and_forth();
#endif
}

static void signal_start_blinks(void)
{
  uint8_t index;

  g_motor_control_debug.state = MOTOR_CONTROL_STATE_ARMED;
  g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_NONE;
  for (index = 0U; index < MOTOR_CONTROL_START_BLINK_COUNT; ++index)
  {
    led_on();
    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_START_BLINK_ON_MS));
    led_off();
    vTaskDelay(pdMS_TO_TICKS(MOTOR_CONTROL_START_BLINK_OFF_MS));
  }
}

void MotorControl_Init(bool run_requested)
{
  s_run_requested = run_requested;
  s_motion_active = false;
  s_position_polling_enabled = false;
  s_external_control_conflict = false;
  s_motor_error_seen = false;
  s_motor_error_code = 0U;
  s_ack_sequence = 0U;
  s_ack_original_id = 0U;
  s_ack_device_id = 0U;
  s_ack_read_index = 0U;
  s_ack_write_index = 0U;
  s_ack_event_count = 0U;
  g_motor_control_debug.state = MOTOR_CONTROL_STATE_BOOT;
  g_motor_control_debug.error = MOTOR_CONTROL_ERROR_NONE;
  g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_NONE;
  g_motor_control_debug.run_requested =
      run_requested ? 1U : 0U;
  g_motor_control_debug.route_mode = MCU_CFG_ROUTE_MODE;
  g_motor_control_debug.configured_speed_tenths = 0U;
  g_motor_control_debug.configured_acceleration_tenths = 0U;
  g_motor_control_debug.configuration_ack_frames = 0U;
  g_motor_control_debug.configuration_ack_timeouts = 0U;
  g_motor_control_debug.config_version = MCU_CFG_VERSION;
  g_motor_control_debug.config_build_id = MCU_CFG_BUILD_ID;
  g_motor_control_plot_debug.layout_version =
      MOTOR_CONTROL_PLOT_LAYOUT_VERSION;
  g_motor_control_plot_debug.heading_area_deg_meters = 0.0f;
  g_motor_control_plot_debug.area_straight_travel_m = 0.0f;
}

void MotorControl_OnCanFrame(const CAN_Frame_t *frame)
{
  uint8_t index;

  if ((frame == NULL) || frame->extended || frame->remote)
  {
    return;
  }

  if (s_motion_active &&
      (frame->id >= MOTOR_CAN_RELEASE_OR_ENABLE_ID) &&
      (frame->id <= MOTOR_CAN_SET_TARGET_ID))
  {
    s_external_control_conflict = true;
    g_motor_control_debug.external_control_conflict = 1U;
  }

  for (index = 0U; index < MOTOR_CONTROL_WHEEL_COUNT; ++index)
  {
    MotorWheel_t *wheel = &s_wheels[index];
    uint16_t heartbeat_id =
        (uint16_t)(MOTOR_HEARTBEAT_BASE_ID + wheel->device_id);
    uint16_t remaining_id =
        (uint16_t)(MOTOR_REMAINING_BASE_ID + wheel->device_id);
    uint16_t result_id =
        (uint16_t)(MOTOR_RESULT_BASE_ID + wheel->device_id);

    if (frame->id == heartbeat_id)
    {
      wheel->heartbeat_seen = true;
      wheel->heartbeat_tick = HAL_GetTick();
      if (index == 0U)
      {
        g_motor_control_debug.left_heartbeat_frames++;
      }
      else
      {
        g_motor_control_debug.right_heartbeat_frames++;
      }
    }
    else if ((frame->id == MOTOR_CAN_QUERY_RESPONSE_ID) &&
             (frame->dlc >= 6U) &&
             (frame->data[0] == wheel->device_id) &&
             (frame->data[1] ==
              MOTOR_CAN_QUERY_POSITION_COMMAND))
    {
      wheel->position = read_i32_le(&frame->data[2]);
      wheel->position_seen = true;
      wheel->position_tick = HAL_GetTick();
      wheel->position_sequence++;
      if (index == 0U)
      {
        g_motor_control_debug.left_position = wheel->position;
        g_motor_control_debug.left_position_frames++;
      }
      else
      {
        g_motor_control_debug.right_position = wheel->position;
        g_motor_control_debug.right_position_frames++;
      }
    }
    else if ((frame->id == remaining_id) && (frame->dlc >= 4U))
    {
      wheel->remaining = read_i32_le(&frame->data[0]);
      wheel->remaining_seen = true;
      wheel->remaining_tick = HAL_GetTick();
      if (index == 0U)
      {
        g_motor_control_debug.left_remaining = wheel->remaining;
      }
      else
      {
        g_motor_control_debug.right_remaining = wheel->remaining;
      }
    }
    else if ((frame->id == result_id) && (frame->dlc >= 2U))
    {
      uint16_t code =
          (uint16_t)(frame->data[0] |
                     ((uint16_t)frame->data[1] << 8U));

      if (code == MOTOR_CAN_COMPLETION_NOTICE)
      {
        wheel->completion_sequence++;
        if (index == 0U)
        {
          g_motor_control_debug.left_completion_frames++;
        }
        else
        {
          g_motor_control_debug.right_completion_frames++;
        }
      }
      else
      {
        wheel->error_seen = true;
        wheel->error_code = code;
        s_motor_error_seen = true;
        s_motor_error_code = code;
        g_motor_control_debug.motor_error_code = code;
      }
    }

    g_motor_control_debug.left_feedback_fresh =
        wheel_is_online(&s_wheels[0]) ? 1U : 0U;
    g_motor_control_debug.right_feedback_fresh =
        wheel_is_online(&s_wheels[1]) ? 1U : 0U;
  }

  if ((frame->id == MOTOR_CAN_ACK_ID) &&
      ((frame->dlc == 2U) || (frame->dlc == 3U)))
  {
    s_ack_original_id =
        (uint16_t)(frame->data[0] |
                   ((uint16_t)frame->data[1] << 8U));
    s_ack_device_id =
        (frame->dlc >= 3U) ? frame->data[2] : 0U;
    s_ack_sequence++;
    enqueue_ack_event(s_ack_original_id, s_ack_device_id);
    g_motor_control_debug.ack_frames++;
    if (s_ack_original_id == MOTOR_CAN_SET_TARGET_ID)
    {
      g_motor_control_debug.target_ack_frames++;
    }
  }
}

void task_motor_control(void const *argument)
{
  (void)argument;

  g_motor_control_debug.task_stack_high_water_words =
      (uint32_t)uxTaskGetStackHighWaterMark(NULL);

  if (!s_run_requested)
  {
    g_motor_control_debug.state = MOTOR_CONTROL_STATE_READY;
    g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_NONE;
    for (;;)
    {
      led_on();
      vTaskDelay(pdMS_TO_TICKS(500U));
      led_off();
      vTaskDelay(pdMS_TO_TICKS(500U));
      g_motor_control_debug.task_stack_high_water_words =
          (uint32_t)uxTaskGetStackHighWaterMark(NULL);
    }
  }

  g_motor_control_debug.state = MOTOR_CONTROL_STATE_WAIT_CAN;
  {
    uint32_t start = HAL_GetTick();

    while (!CAN_IsReady())
    {
      if (elapsed_reached(start, MOTOR_CONTROL_ONLINE_TIMEOUT_MS))
      {
        (void)abort_motion(MOTOR_CONTROL_ERROR_CAN);
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(20U));
    }
  }

  if (g_motor_control_debug.state != MOTOR_CONTROL_STATE_ERROR)
  {
    g_motor_control_debug.state = MOTOR_CONTROL_STATE_WAIT_GYRO;
    if (!wait_for_gyro_calibration())
    {
      (void)abort_motion(MOTOR_CONTROL_ERROR_GYRO_CALIBRATION);
    }
  }

  if (g_motor_control_debug.state != MOTOR_CONTROL_STATE_ERROR)
  {
    g_motor_control_debug.state = MOTOR_CONTROL_STATE_WAIT_MOTORS;
    s_position_polling_enabled = true;
    reset_next_position_poll();
    if (!initialize_both_wheels())
    {
      (void)abort_motion(
          (g_motor_control_debug.error == MOTOR_CONTROL_ERROR_NONE)
              ? MOTOR_CONTROL_ERROR_MOTOR_NOT_FOUND
              : g_motor_control_debug.error);
    }
  }

  if (g_motor_control_debug.state != MOTOR_CONTROL_STATE_ERROR)
  {
    release_both_wheels();
  }

  if (g_motor_control_debug.state != MOTOR_CONTROL_STATE_ERROR)
  {
    signal_start_blinks();
    g_motor_control_debug.state = MOTOR_CONTROL_STATE_RUNNING;
    if (!check_runtime_health() || !run_selected_route())
    {
      if (g_motor_control_debug.state != MOTOR_CONTROL_STATE_ERROR)
      {
        (void)abort_motion(
            (g_motor_control_debug.error == MOTOR_CONTROL_ERROR_NONE)
                ? MOTOR_CONTROL_ERROR_INTERNAL
                : g_motor_control_debug.error);
      }
    }
    else
    {
      g_motor_control_debug.state = MOTOR_CONTROL_STATE_DONE;
      g_motor_control_debug.error = MOTOR_CONTROL_ERROR_NONE;
    }
  }

  s_motion_active = false;
  s_position_polling_enabled = false;
  release_both_wheels();

  if (g_motor_control_debug.state == MOTOR_CONTROL_STATE_DONE)
  {
    led_off();
    for (;;)
    {
      vTaskDelay(pdMS_TO_TICKS(1000U));
      g_motor_control_debug.task_stack_high_water_words =
          (uint32_t)uxTaskGetStackHighWaterMark(NULL);
    }
  }

  g_motor_control_debug.state = MOTOR_CONTROL_STATE_ERROR;
  g_motor_control_debug.phase = MOTOR_CONTROL_PHASE_RELEASING;
  if (g_motor_control_debug.error == MOTOR_CONTROL_ERROR_NONE)
  {
    set_error(MOTOR_CONTROL_ERROR_INTERNAL);
  }
  for (;;)
  {
    led_on();
    vTaskDelay(pdMS_TO_TICKS(100U));
    led_off();
    vTaskDelay(pdMS_TO_TICKS(100U));
    g_motor_control_debug.task_stack_high_water_words =
        (uint32_t)uxTaskGetStackHighWaterMark(NULL);
  }
}
