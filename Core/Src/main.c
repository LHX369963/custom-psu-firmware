/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "encoder.h"
#include "mcp4728.h"
#include "tm1640.h"
#include "calibration.h"
#include "bootloader_interface.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  PROTECTION_OK = 0,
  PROTECTION_VOLTAGE,
  PROTECTION_OVERCURRENT
} ProtectionFault;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VOLTAGE_RELATIVE_TOLERANCE_PERCENT 5u
#define VOLTAGE_ABSOLUTE_TOLERANCE_MV 50u
#define DISPLAY_AVERAGE_SAMPLES 10u
#define SLOW_TRIM_SAMPLES 10u
#define SLOW_TRIM_PERCENT 5u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static bool app_dac_found;
static uint8_t app_dac_address;
static bool output_enabled;
static uint32_t target_voltage_mv = 5000u;
static uint32_t target_current_ma = 1000u;
/* Digit zero is the leftmost displayed digit.  Voltage and current keep
   independent selections because the middle encoder now advances them in
   opposite directions. */
static uint8_t voltage_digit = 0u;
static uint8_t current_digit = 0u;
static bool show_set_values = true;
static uint32_t actual_voltage_mv;
static uint32_t actual_current_ma;
static uint32_t actual_power_mw;
/* Display-only rolling averages; protection and UART retain live readings. */
static uint32_t display_history[DISPLAY_AVERAGE_SAMPLES][3];
static uint64_t display_sums[3];
static uint32_t display_voltage_mv;
static uint32_t display_current_ma;
static uint32_t display_power_mw;
static uint8_t display_sample_count;
static uint8_t display_sample_index;
/* A slow outer loop trims calibrated feed-forward DAC codes. The analog
   CV/CC loops still regulate the output; raw SET bypasses this outer loop. */
static bool slow_trim_enabled = true;
static bool slow_trim_raw_mode;
static bool slow_trim_cc;
static uint8_t slow_trim_samples;
static uint32_t slow_trim_sum;
static int16_t voltage_trim_codes;
static int16_t current_trim_codes;
static ProtectionFault protection_fault;
static ProtectionFault protection_pending_fault;
static uint32_t protection_ignore_until;
static uint32_t protection_bad_since;
static bool voltage_decay_expected;
static uint32_t voltage_decay_ceiling_mv;
static uint32_t voltage_decay_deadline;
/* USART1 remains at the hardware-qualified 9600 baud.  A compact binary
   snapshot is emitted after every 50 ms measurement update (20 Hz). */
#define UART_TX_SIZE 1024u
#define UART_RX_SIZE 128u
#define TELEMETRY_FRAME_SIZE 12u
static uint8_t uart_tx[UART_TX_SIZE];
static volatile uint16_t uart_tx_head;
static volatile uint16_t uart_tx_tail;
static uint8_t telemetry_tx[TELEMETRY_FRAME_SIZE];
static volatile uint8_t telemetry_tx_used;
static volatile uint8_t telemetry_tx_index;
static uint16_t telemetry_sequence;
static bool telemetry_enabled = true;
static uint8_t uart_rx_byte;
static uint8_t uart_rx[UART_RX_SIZE];
static volatile uint16_t uart_rx_head;
static volatile uint16_t uart_rx_tail;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static bool current_limit_active(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void service_uart_tx(void)
{
  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE) == RESET) return;
  /* A due telemetry frame preempts the low-priority ASCII response stream,
     even between response bytes.  The host parser strips framed binary data
     before reassembling ASCII lines. */
  if (telemetry_tx_used) {
    huart1.Instance->DR = telemetry_tx[telemetry_tx_index++];
    if (telemetry_tx_index == TELEMETRY_FRAME_SIZE) {
      telemetry_tx_index = 0u;
      telemetry_tx_used = 0u;
    }
  } else if (uart_tx_tail != uart_tx_head) {
    huart1.Instance->DR = uart_tx[uart_tx_tail];
    uart_tx_tail = (uint16_t)((uart_tx_tail + 1u) % UART_TX_SIZE);
  }
}

static uint16_t uart_tx_free(void)
{
  return (uint16_t)((uart_tx_tail + UART_TX_SIZE - uart_tx_head - 1u) %
                    UART_TX_SIZE);
}

static bool uart_queue(const uint8_t *data, uint16_t length)
{
  if (uart_tx_free() < length) return false;
  for (uint16_t i = 0u; i < length; ++i) {
    uart_tx[uart_tx_head] = data[i];
    uart_tx_head = (uint16_t)((uart_tx_head + 1u) % UART_TX_SIZE);
  }
  return true;
}

static void uart_log(const char *message)
{
  const uint8_t *data = (const uint8_t *)message;
  uint16_t length = (uint16_t)strlen(message);
  while (!uart_queue(data, length)) service_uart_tx();
}

static void uart_flush(void)
{
  while (telemetry_tx_used || uart_tx_tail != uart_tx_head) service_uart_tx();
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET) {}
}

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xffffu;
  for (uint16_t i = 0u; i < length; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0u; bit < 8u; ++bit) {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) :
                              (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void put_u16_le(uint8_t *out, uint16_t value)
{
  out[0] = (uint8_t)value;
  out[1] = (uint8_t)(value >> 8);
}

static void emit_telemetry(void)
{
  uint8_t frame[TELEMETRY_FRAME_SIZE];
  uint8_t status = (output_enabled ? 1u : 0u) |
                   (current_limit_active() ? 2u : 0u) |
                   ((uint8_t)protection_fault << 2);
  frame[0] = 0xa5u; frame[1] = 0x5au;
  frame[2] = 2u; /* compact telemetry frame type/version */
  put_u16_le(&frame[3], telemetry_sequence++);
  put_u16_le(&frame[5], (uint16_t)actual_voltage_mv);
  put_u16_le(&frame[7], (uint16_t)actual_current_ma);
  frame[9] = status;
  put_u16_le(&frame[10], crc16_ccitt(frame, 10u));
  /* 12 bytes need 12.5 ms at 9600 8N1, well below the 50 ms period.
     If this ever fires, preserving the already-started frame is safer than
     corrupting it; the sequence gap makes the missed snapshot explicit. */
  if (!telemetry_tx_used) {
    memcpy(telemetry_tx, frame, sizeof(frame));
    telemetry_tx_index = 0u;
    telemetry_tx_used = 1u;
  }
}

static uint16_t adc_read_channel(uint32_t channel)
{
  ADC_ChannelConfTypeDef config = {0};
  config.Channel = channel;
  config.Rank = ADC_REGULAR_RANK_1;
  config.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;

  if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)
  {
    return 0xffffu;
  }
  if (HAL_ADC_Start(&hadc1) != HAL_OK)
  {
    return 0xffffu;
  }
  if (HAL_ADC_PollForConversion(&hadc1, 20u) != HAL_OK)
  {
    HAL_ADC_Stop(&hadc1);
    return 0xffffu;
  }

  uint16_t value = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return value;
}

static void log_adc_values(void)
{
  char line[128];
  uint16_t voltage_raw = adc_read_channel(ADC_CHANNEL_0);
  uint16_t current_raw = adc_read_channel(ADC_CHANNEL_1);
  uint32_t voltage_mv = ((uint32_t)voltage_raw * 3300u + 2047u) / 4095u;
  uint32_t current_mv = ((uint32_t)current_raw * 3300u + 2047u) / 4095u;

  snprintf(line, sizeof(line),
           "ADC voltage_feedback=%u (%lu mV), current_feedback=%u (%lu mV)\r\n",
           voltage_raw, (unsigned long)voltage_mv,
           current_raw, (unsigned long)current_mv);
  uart_log(line);
}

static HAL_StatusTypeDef set_control_codes(uint8_t dac_address,
                                           uint16_t voltage_code,
                                           uint16_t current_code)
{
#ifdef ADDATEST_DISABLE_ZERO_CLAMP
  /* Diagnostic/no-clamp build: PB14/PB15 are analog inputs. Never touch
     their output latches; only the MCP4728 controls the two nodes. */
  return MCP4728_WriteInternalRef2x(&hi2c1, dac_address,
                                   voltage_code, current_code, 0u, 0u);
#else
  /* Clamp both control nodes before changing the DAC. On any communication
     failure the nodes remain forced low. */
  HAL_GPIO_WritePin(VOLTAGE_ZERO_CLAMP_GPIO_Port,
                    VOLTAGE_ZERO_CLAMP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(CURRENT_ZERO_CLAMP_GPIO_Port,
                    CURRENT_ZERO_CLAMP_Pin, GPIO_PIN_RESET);

  HAL_StatusTypeDef status =
      MCP4728_WriteInternalRef2x(&hi2c1, dac_address,
                                voltage_code, current_code, 0u, 0u);
  if (status == HAL_OK)
  {
    if (voltage_code != 0u)
    {
      HAL_GPIO_WritePin(VOLTAGE_ZERO_CLAMP_GPIO_Port,
                        VOLTAGE_ZERO_CLAMP_Pin, GPIO_PIN_SET);
    }
    if (current_code != 0u)
    {
      HAL_GPIO_WritePin(CURRENT_ZERO_CLAMP_GPIO_Port,
                        CURRENT_ZERO_CLAMP_Pin, GPIO_PIN_SET);
    }
  }
  return status;
#endif
}

static uint16_t voltage_mv_to_code(uint32_t mv)
{
  return Calibration_ValueToCode(CAL_VSET, mv);
}

static uint16_t current_ma_to_code(uint32_t ma)
{
  return Calibration_ValueToCode(CAL_ISET, ma);
}

static void protection_arm(void)
{
  protection_ignore_until = HAL_GetTick() + 500u;
  protection_bad_since = 0u;
  protection_pending_fault = PROTECTION_OK;
}

static uint32_t voltage_tolerance_mv(uint32_t target)
{
  /* Accept deviations up to max(5% of setpoint, 50 mV), inclusive. */
  uint32_t relative = (uint32_t)((uint64_t)target *
      VOLTAGE_RELATIVE_TOLERANCE_PERCENT / 100u);
  return relative > VOLTAGE_ABSOLUTE_TOLERANCE_MV ? relative :
      VOLTAGE_ABSOLUTE_TOLERANCE_MV;
}

static bool voltage_above_limit(uint32_t actual, uint32_t target)
{
  /* Preserve the existing residual-voltage limit at a zero setpoint. */
  if (target == 0u) return actual >= 100u;
  return actual > target && actual - target > voltage_tolerance_mv(target);
}

static bool voltage_below_limit(uint32_t actual, uint32_t target)
{
  return actual < target && target - actual > voltage_tolerance_mv(target);
}

static void protection_begin_voltage_decay(uint32_t previous_target_mv)
{
  uint32_t ceiling = actual_voltage_mv;
  if (previous_target_mv > ceiling) ceiling = previous_target_mv;
  if (voltage_decay_expected && voltage_decay_ceiling_mv > ceiling) {
    ceiling = voltage_decay_ceiling_mv;
  }
  voltage_decay_expected = true;
  voltage_decay_ceiling_mv = ceiling;
  voltage_decay_deadline = HAL_GetTick() + 120000u;
  protection_arm();
}

static void protection_note_voltage_target(uint32_t previous_target_mv,
                                           uint32_t new_target_mv)
{
  if (voltage_above_limit(actual_voltage_mv, new_target_mv) &&
      (new_target_mv < previous_target_mv || voltage_decay_expected)) {
    protection_begin_voltage_decay(previous_target_mv);
  } else if (!voltage_above_limit(actual_voltage_mv, new_target_mv)) {
    voltage_decay_expected = false;
  }
}

static void protection_note_output_enable(void)
{
  if (voltage_above_limit(actual_voltage_mv, target_voltage_mv)) {
    protection_begin_voltage_decay(actual_voltage_mv);
  } else {
    voltage_decay_expected = false;
  }
}

static void slow_trim_reset(void)
{
  slow_trim_samples = 0u;
  slow_trim_sum = 0u;
  voltage_trim_codes = 0;
  current_trim_codes = 0;
}

static void slow_trim_set_enabled(bool enabled)
{
  slow_trim_enabled = enabled;
  slow_trim_samples = 0u;
  slow_trim_sum = 0u;
}

static void apply_targets(void)
{
  slow_trim_reset();
  slow_trim_raw_mode = false;
  if (!app_dac_found) return;
  if (!output_enabled) {
    set_control_codes(app_dac_address, 0u, 0u);
  } else {
    set_control_codes(app_dac_address, voltage_mv_to_code(target_voltage_mv),
                      current_ma_to_code(target_current_ma));
    protection_arm();
  }
}

static bool current_limit_active(void)
{
  bool cc_input = HAL_GPIO_ReadPin(CC_CV_STATUS_GPIO_Port,
                                   CC_CV_STATUS_Pin) == GPIO_PIN_SET;
  bool near_current_limit = target_current_ma != 0u &&
      (uint64_t)actual_current_ma * 100u >=
          (uint64_t)target_current_ma * 95u;
  return output_enabled && (cc_input || near_current_limit);
}

static void update_display_average(void)
{
  const uint32_t values[3] = {
    actual_voltage_mv, actual_current_ma, actual_power_mw
  };
  if (display_sample_count < DISPLAY_AVERAGE_SAMPLES) ++display_sample_count;
  for (uint8_t channel = 0u; channel < 3u; ++channel) {
    display_sums[channel] -= display_history[display_sample_index][channel];
    display_history[display_sample_index][channel] = values[channel];
    display_sums[channel] += values[channel];
  }
  display_voltage_mv = (uint32_t)((display_sums[0] + display_sample_count / 2u) /
                                  display_sample_count);
  display_current_ma = (uint32_t)((display_sums[1] + display_sample_count / 2u) /
                                  display_sample_count);
  display_power_mw = (uint32_t)((display_sums[2] + display_sample_count / 2u) /
                                display_sample_count);
  display_sample_index = (uint8_t)((display_sample_index + 1u) %
                                   DISPLAY_AVERAGE_SAMPLES);
}

static void refresh_display(void)
{
  if (protection_fault != PROTECTION_OK) {
    TM1640_SetError(((HAL_GetTick() / 350u) & 1u) != 0u);
    return;
  }
  uint32_t voltage_mv = show_set_values ? target_voltage_mv : display_voltage_mv;
  uint32_t current_ma = show_set_values ? target_current_ma : display_current_ma;
  bool cc = current_limit_active();
  uint16_t blank_mask = 0u;
  if (show_set_values && ((HAL_GetTick() / 350u) & 1u) == 0u) {
    blank_mask = (uint16_t)((1u << voltage_digit) |
                            (1u << (current_digit + 3u)));
  }
  /* Average measured power, including in the setpoint view. */
  TM1640_SetMeasurementsMasked(voltage_mv, current_ma, display_power_mw,
                               show_set_values,
                               output_enabled && !cc, cc, blank_mask);
}

static const char *protection_name(void)
{
  switch (protection_fault) {
    case PROTECTION_VOLTAGE: return "VOLTAGE";
    case PROTECTION_OVERCURRENT: return "OVERCURRENT";
    default: return "NONE";
  }
}

static void protection_clear(void)
{
  protection_fault = PROTECTION_OK;
  protection_bad_since = 0u;
  protection_pending_fault = PROTECTION_OK;
  voltage_decay_expected = false;
  output_enabled = false;
  apply_targets();
  refresh_display();
  uart_log("OK FAULT CLEARED; output remains OFF\r\n");
}

static void protection_trip(ProtectionFault fault)
{
  char line[144];
  protection_fault = fault;
  protection_bad_since = 0u;
  voltage_decay_expected = false;
  output_enabled = false;
  apply_targets();
  snprintf(line, sizeof(line),
           "ERR %s; output OFF; setU=%lu actualU=%lu setI=%lu actualI=%lu\r\n",
           protection_name(), (unsigned long)target_voltage_mv,
           (unsigned long)actual_voltage_mv, (unsigned long)target_current_ma,
           (unsigned long)actual_current_ma);
  uart_log(line);
  refresh_display();
}

static void protection_evaluate(uint32_t now)
{
  if (!output_enabled || protection_fault != PROTECTION_OK ||
      (int32_t)(now - protection_ignore_until) < 0) {
    protection_bad_since = 0u;
    return;
  }

  bool current_limited = current_limit_active();

  bool voltage_high = voltage_above_limit(actual_voltage_mv,
                                          target_voltage_mv);
  if (voltage_decay_expected) {
    bool reached_new_target = !voltage_high;
    bool exceeded_old_voltage = voltage_above_limit(actual_voltage_mv,
                                                    voltage_decay_ceiling_mv);
    bool timed_out = (int32_t)(now - voltage_decay_deadline) >= 0;
    if (reached_new_target) {
      voltage_decay_expected = false;
    } else if (!exceeded_old_voltage && !timed_out) {
      /* The output capacitor cannot be actively discharged.  A voltage that
         is still below the pre-change level is stored energy, not a newly
         generated overvoltage; overcurrent protection remains active. */
      voltage_high = false;
    }
  }
  bool voltage_low = !current_limited &&
      voltage_below_limit(actual_voltage_mv, target_voltage_mv);
  bool overcurrent = target_current_ma == 0u ? actual_current_ma >= 50u :
      (uint64_t)actual_current_ma * 100u >=
          (uint64_t)target_current_ma * 105u;

  ProtectionFault candidate = overcurrent ? PROTECTION_OVERCURRENT :
                              (voltage_high || voltage_low) ?
                                  PROTECTION_VOLTAGE : PROTECTION_OK;
  if (candidate == PROTECTION_OK) {
    protection_bad_since = 0u;
    protection_pending_fault = PROTECTION_OK;
  } else if (protection_bad_since == 0u ||
             candidate != protection_pending_fault) {
    protection_bad_since = now;
    protection_pending_fault = candidate;
  } else if ((uint32_t)(now - protection_bad_since) >= 250u) {
    protection_trip(candidate);
  }
}

static uint32_t slow_trim_deadband(CalibrationChannel read_channel,
                                   CalibrationChannel set_channel)
{
  /* Half an ADC/DAC LSB, rounded up in mV/mA. Do not hunt for precision
     finer than the calibrated converters can resolve. */
  uint32_t read_gain = (uint32_t)Calibration_Get(read_channel)->gain;
  uint32_t set_gain = (uint32_t)Calibration_Get(set_channel)->gain;
  uint32_t gain = read_gain > set_gain ? read_gain : set_gain;
  return (gain + 1999999u) / 2000000u;
}

static int16_t slow_trim_next(CalibrationChannel channel, uint32_t target,
                              int16_t correction, int32_t direction)
{
  uint16_t base = Calibration_ValueToCode(channel, target);
  if (base == 0u) return 0;
  uint32_t limit = channel == CAL_VSET ? voltage_tolerance_mv(target) :
      (uint32_t)((uint64_t)target * SLOW_TRIM_PERCENT / 100u);
  int32_t bound = (int32_t)((uint64_t)limit * 1000000u /
                            (uint32_t)Calibration_Get(channel)->gain);
  if (bound > 4095) bound = 4095;
  int32_t next = correction + direction;
  if (next > bound) next = bound;
  if (next < -bound) next = -bound;
  /* Nonzero controls remain released; never raise a zero/clamped target. */
  if ((int32_t)base + next < 1) next = 1 - (int32_t)base;
  if ((int32_t)base + next > 4095) next = 4095 - (int32_t)base;
  return (int16_t)next;
}

static void service_slow_trim(uint32_t now)
{
  bool cc = HAL_GPIO_ReadPin(CC_CV_STATUS_GPIO_Port,
                             CC_CV_STATUS_Pin) == GPIO_PIN_SET;
  if (!slow_trim_enabled || slow_trim_raw_mode || !app_dac_found ||
      !output_enabled || protection_fault != PROTECTION_OK ||
      protection_pending_fault != PROTECTION_OK || voltage_decay_expected ||
      (int32_t)(now - protection_ignore_until) < 0 ||
      target_voltage_mv == 0u || target_current_ma == 0u ||
      (cc ? actual_current_ma == 0u : actual_voltage_mv == 0u) ||
      (!cc && current_limit_active())) {
    slow_trim_samples = 0u;
    slow_trim_sum = 0u;
    return;
  }
  if (slow_trim_samples == 0u || slow_trim_cc != cc) {
    slow_trim_cc = cc;
    slow_trim_samples = 0u;
    slow_trim_sum = 0u;
  }
  slow_trim_sum += cc ? actual_current_ma : actual_voltage_mv;
  if (++slow_trim_samples < SLOW_TRIM_SAMPLES) return;

  uint32_t measured = (slow_trim_sum + SLOW_TRIM_SAMPLES / 2u) /
                       SLOW_TRIM_SAMPLES;
  slow_trim_samples = 0u;
  slow_trim_sum = 0u;
  uint32_t target = cc ? target_current_ma : target_voltage_mv;
  uint32_t deadband = slow_trim_deadband(cc ? CAL_IREAD : CAL_VREAD,
                                        cc ? CAL_ISET : CAL_VSET);
  int32_t error = (int32_t)target - (int32_t)measured;
  int32_t direction = error > (int32_t)deadband ? 1 :
                       error < -(int32_t)deadband ? -1 : 0;
  if (direction == 0) return;
  int16_t old = cc ? current_trim_codes : voltage_trim_codes;
  int16_t next = slow_trim_next(cc ? CAL_ISET : CAL_VSET, target,
                                old, direction);
  if (next == old) return;
  int16_t next_voltage = cc ? voltage_trim_codes : next;
  int16_t next_current = cc ? next : current_trim_codes;
  uint16_t voltage_code = (uint16_t)
      ((int32_t)voltage_mv_to_code(target_voltage_mv) + next_voltage);
  uint16_t current_code = (uint16_t)
      ((int32_t)current_ma_to_code(target_current_ma) + next_current);

  /* Continuous volatile update: set_control_codes() would pulse both zero
     clamps. Do not re-arm protection or change the user's targets here. */
  if (MCP4728_WriteInternalRef2x(&hi2c1, app_dac_address,
                                voltage_code, current_code, 0u, 0u) != HAL_OK) {
    uart_log("ERROR slow trim I2C write failed; output OFF\r\n");
    protection_trip(PROTECTION_VOLTAGE);
    return;
  }
  voltage_trim_codes = next_voltage;
  current_trim_codes = next_current;
}

static void log_state(void)
{
  char line[192];
  snprintf(line, sizeof(line),
           "STATE output=%u setU=%lu mV setI=%lu mA actualU=%lu mV "
           "actualI=%lu mA actualP=%lu mW view=%s vdigit=%u idigit=%u "
           "cc=%u settling=%u fault=%s\r\n",
           output_enabled ? 1u : 0u, (unsigned long)target_voltage_mv,
           (unsigned long)target_current_ma, (unsigned long)actual_voltage_mv,
           (unsigned long)actual_current_ma, (unsigned long)actual_power_mw,
           show_set_values ? "set" : "live", voltage_digit, current_digit,
           current_limit_active() ? 1u : 0u,
           voltage_decay_expected ? 1u : 0u, protection_name());
  uart_log(line);
}

static void log_identity(void)
{
  const uint32_t *uid = (const uint32_t *)0x1FFFF7E8u;
  char line[96];
  snprintf(line, sizeof(line),
           "ID model=NPS3010 protocol=3 uid=%08lX%08lX%08lX\r\n",
           (unsigned long)uid[0], (unsigned long)uid[1],
           (unsigned long)uid[2]);
  uart_log(line);
}

static const char *calibration_name(CalibrationChannel channel)
{
  static const char *names[CAL_CHANNEL_COUNT] = {
    "VSET", "ISET", "VREAD", "IREAD"
  };
  return channel < CAL_CHANNEL_COUNT ? names[channel] : "?";
}

static bool calibration_channel(const char *name, CalibrationChannel *channel)
{
  for (uint8_t i = 0u; i < CAL_CHANNEL_COUNT; ++i) {
    if (strcmp(name, calibration_name((CalibrationChannel)i)) == 0) {
      *channel = (CalibrationChannel)i;
      return true;
    }
  }
  return false;
}

static void log_calibration(void)
{
  char line[112];
  snprintf(line, sizeof(line), "CAL source=%s version=2 sequence=%lu crc=%08lX\r\n",
           Calibration_IsStored() ? "flash" : "ram",
           (unsigned long)Calibration_Sequence(),
           (unsigned long)Calibration_Crc());
  uart_log(line);
  for (uint8_t i = 0u; i < CAL_CHANNEL_COUNT; ++i) {
    const CalibrationLinear *linear =
        Calibration_Get((CalibrationChannel)i);
    snprintf(line, sizeof(line), "CAL %s gain=%ld offset=%ld\r\n",
             calibration_name((CalibrationChannel)i),
             (long)linear->gain, (long)linear->offset);
    uart_log(line);
  }
}

static void calibration_output_off(void)
{
  output_enabled = false;
  apply_targets();
  refresh_display();
}

static void execute_command(char *line)
{
  unsigned int voltage_code = 0u;
  unsigned int current_code = 0u;
  unsigned long value = 0u;
  char channel_name[8] = {0};
  long gain = 0;
  long offset = 0;

  if (strcmp(line, "ID") == 0) {
    log_identity();
  } else if (strcmp(line, "ZERO") == 0) {
    output_enabled = false;
    apply_targets();
    refresh_display();
    uart_log("OK ZERO\r\n");
  } else if (strcmp(line, "READ") == 0) {
    log_adc_values();
  } else if (strcmp(line, "STATE") == 0) {
    log_state();
  } else if (strcmp(line, "TELEM ON") == 0) {
    telemetry_enabled = true;
    uart_log("OK TELEM ON\r\n");
  } else if (strcmp(line, "TELEM OFF") == 0) {
    telemetry_enabled = false;
    uart_log("OK TELEM OFF\r\n");
  } else if (strcmp(line, "FAULT?") == 0) {
    char response[48];
    snprintf(response, sizeof(response), "FAULT %s\r\n", protection_name());
    uart_log(response);
  } else if (strcmp(line, "FAULT CLEAR") == 0) {
    protection_clear();
  } else if (strcmp(line, "TRIM?") == 0) {
    char response[96];
    snprintf(response, sizeof(response),
             "TRIM enabled=%u raw=%u voltage_codes=%d current_codes=%d\r\n",
             slow_trim_enabled ? 1u : 0u, slow_trim_raw_mode ? 1u : 0u,
             (int)voltage_trim_codes, (int)current_trim_codes);
    uart_log(response);
  } else if (strcmp(line, "TRIM ON") == 0) {
    slow_trim_set_enabled(true);
    uart_log("OK TRIM ON\r\n");
  } else if (strcmp(line, "TRIM OFF") == 0) {
    slow_trim_set_enabled(false);
    uart_log("OK TRIM OFF\r\n");
  } else if (strcmp(line, "CAL?") == 0 ||
             strcmp(line, "CAL SHOW") == 0) {
    log_calibration();
  } else if (sscanf(line, "%7s %ld %ld",
                    channel_name, &gain, &offset) == 3 &&
             (strcmp(channel_name, "CVS") == 0 ||
              strcmp(channel_name, "CIS") == 0 ||
              strcmp(channel_name, "CVR") == 0 ||
              strcmp(channel_name, "CIR") == 0)) {
    CalibrationChannel channel =
        strcmp(channel_name, "CVS") == 0 ? CAL_VSET :
        strcmp(channel_name, "CIS") == 0 ? CAL_ISET :
        strcmp(channel_name, "CVR") == 0 ? CAL_VREAD : CAL_IREAD;
    if (!Calibration_Set(channel, (int32_t)gain, (int32_t)offset)) {
      uart_log("ERROR invalid calibration coefficient\r\n");
    } else {
      calibration_output_off();
      uart_log("OK CAL SET RAM ONLY; output OFF\r\n");
    }
  } else if (sscanf(line, "CAL SET %7s %ld %ld",
                    channel_name, &gain, &offset) == 3) {
    CalibrationChannel channel;
    if (!calibration_channel(channel_name, &channel) ||
        !Calibration_Set(channel, (int32_t)gain, (int32_t)offset)) {
      uart_log("ERROR invalid calibration channel or coefficient\r\n");
    } else {
      calibration_output_off();
      uart_log("OK CAL SET RAM ONLY; output OFF\r\n");
    }
  } else if (strcmp(line, "CAL SAVE") == 0) {
    calibration_output_off();
    if (Calibration_Save()) {
      uart_log("OK CAL SAVED; output OFF\r\n");
      log_calibration();
    } else {
      uart_log("ERROR CAL SAVE failed; output OFF\r\n");
    }
  } else if (strcmp(line, "CAL LOAD") == 0) {
    calibration_output_off();
    if (Calibration_Load()) {
      uart_log("OK CAL LOADED; output OFF\r\n");
      log_calibration();
    } else {
      uart_log("ERROR no valid stored calibration\r\n");
    }
  } else if (strcmp(line, "CAL DEFAULT") == 0) {
    calibration_output_off();
    Calibration_UseDefaults();
    uart_log("OK CAL DEFAULT RAM ONLY; use CAL SAVE to persist\r\n");
    log_calibration();
  } else if (strcmp(line, "FWUPDATE") == 0) {
    /* Make the power output safe before transferring control.  The resident
       bootloader also asserts both hardware zero clamps immediately at reset. */
    calibration_output_off();
    uart_log("OK FWUPDATE; output OFF; entering bootloader\r\n");
    uart_flush();
    HAL_Delay(20u);
    __disable_irq();
    Bootloader_Request();
    NVIC_SystemReset();
  } else if (strcmp(line, "VIEW SET") == 0) {
    show_set_values = true;
    refresh_display();
    uart_log("OK VIEW SET\r\n");
  } else if (strcmp(line, "VIEW LIVE") == 0) {
    show_set_values = false;
    refresh_display();
    uart_log("OK VIEW LIVE\r\n");
  } else if (sscanf(line, "VSET %lu", &value) == 1) {
    uint32_t maximum = Calibration_CodeToValue(CAL_VSET, 4095u);
    if (value > maximum) value = maximum;
    uint32_t previous = target_voltage_mv;
    target_voltage_mv = (uint32_t)value;
    protection_note_voltage_target(previous, target_voltage_mv);
    apply_targets();
    refresh_display();
    uart_log("OK VSET\r\n");
  } else if (sscanf(line, "ISET %lu", &value) == 1) {
    uint32_t maximum = Calibration_CodeToValue(CAL_ISET, 4095u);
    if (value > maximum) value = maximum;
    target_current_ma = (uint32_t)value;
    apply_targets();
    refresh_display();
    uart_log("OK ISET\r\n");
  } else if (strcmp(line, "ON") == 0) {
    if (protection_fault != PROTECTION_OK) {
      uart_log("ERROR fault latched; use FAULT CLEAR first\r\n");
    } else {
      protection_note_output_enable();
      output_enabled = true;
      /* Match the local middle-button workflow: an active output shows stable
         live measurements instead of leaving the editable digits blinking. */
      show_set_values = false;
      apply_targets();
      refresh_display();
      uart_log("OK ON\r\n");
    }
  } else if (strcmp(line, "OFF") == 0) {
    output_enabled = false;
    show_set_values = true;
    apply_targets();
    refresh_display();
    uart_log("OK OFF\r\n");
  } else if (sscanf(line, "SET %u %u", &voltage_code, &current_code) == 2) {
    if (voltage_code > 4095u || current_code > 4095u) {
      uart_log("ERROR DAC code exceeds 4095\r\n");
    } else if (protection_fault != PROTECTION_OK) {
      uart_log("ERROR fault latched; use FAULT CLEAR first\r\n");
    } else if (!app_dac_found) {
      uart_log("ERROR MCP4728 unavailable\r\n");
    } else if (set_control_codes(app_dac_address, (uint16_t)voltage_code,
                                 (uint16_t)current_code) == HAL_OK) {
      char response[64];
      slow_trim_reset();
      slow_trim_raw_mode = true;
      bool was_enabled = output_enabled;
      uint32_t previous_voltage_mv = target_voltage_mv;
      output_enabled = voltage_code != 0u || current_code != 0u;
      target_voltage_mv =
          Calibration_CodeToValue(CAL_VSET, (uint16_t)voltage_code);
      target_current_ma =
          Calibration_CodeToValue(CAL_ISET, (uint16_t)current_code);
      protection_note_voltage_target(previous_voltage_mv, target_voltage_mv);
      if (output_enabled && !was_enabled) protection_note_output_enable();
      if (output_enabled) protection_arm();
      refresh_display();
      snprintf(response, sizeof(response), "OK SET %u %u\r\n",
               voltage_code, current_code);
      uart_log(response);
    } else {
      uart_log("ERROR I2C write failed\r\n");
    }
  } else {
    uart_log("ERROR unknown command\r\n");
  }
}

static void poll_uart_commands(void)
{
  static char line[96];
  static uint32_t used;
  uint8_t byte;
  while (uart_rx_tail != uart_rx_head) {
    byte = uart_rx[uart_rx_tail];
    uart_rx_tail = (uint16_t)((uart_rx_tail + 1u) % UART_RX_SIZE);
    if (byte == '\r' || byte == '\n') {
      if (used != 0u) {
        line[used] = '\0';
        execute_command(line);
        used = 0u;
      }
    } else if (used + 1u < sizeof(line)) {
      line[used++] = (char)byte;
    } else {
      used = 0u;
      uart_log("ERROR command too long\r\n");
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance == USART1) {
    uint16_t next = (uint16_t)((uart_rx_head + 1u) % UART_RX_SIZE);
    if (next != uart_rx_tail) {
      uart_rx[uart_rx_head] = uart_rx_byte;
      uart_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1u);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance == USART1)
    (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1u);
}

static uint32_t digit_step(uint32_t value, uint8_t digit)
{
  /* Below 10 units the display is X.XX; from 10 units it is XX.X. */
  if (value < 10000u) {
    return digit == 0u ? 1000u : digit == 1u ? 100u : 10u;
  }
  return digit == 0u ? 10000u : digit == 1u ? 1000u : 100u;
}

static uint32_t adjust_value(uint32_t value, int16_t delta,
                             uint32_t maximum, uint8_t *digit)
{
  uint32_t step = digit_step(value, *digit);
  int64_t next = (int64_t)value + (int64_t)delta * step;
  if (next < 0) next = 0;
  if ((uint64_t)next > maximum) next = maximum;

  /* Preserve the decimal place selected by the user across X.XX <-> XX.X.
     Example: the 1 V digit moves from display position 0 to position 1 when
     9.00 carries to 10.0, so the next detent produces 11.0, not 20.0. */
  if (value < 10000u && (uint32_t)next >= 10000u) {
    if (*digit < 2u) ++*digit;
  } else if (value >= 10000u && (uint32_t)next < 10000u) {
    if (*digit > 0u) --*digit;
  }
  return (uint32_t)next;
}

static uint8_t next_digit(uint8_t digit)
{
  return (uint8_t)((digit + 1u) % 3u);
}

static void handle_encoders(void)
{
  int16_t dv = Encoders_TakeDelta(0u);
  int16_t ds = Encoders_TakeDelta(1u);
  int16_t di = Encoders_TakeDelta(2u);
  bool changed = false;

  if (dv != 0) {
    uint32_t maximum = Calibration_CodeToValue(CAL_VSET, 4095u);
    uint32_t previous = target_voltage_mv;
    target_voltage_mv = adjust_value(target_voltage_mv, dv, maximum,
                                     &voltage_digit);
    protection_note_voltage_target(previous, target_voltage_mv);
    changed = true;
  }
  if (di != 0) {
    uint32_t maximum = Calibration_CodeToValue(CAL_ISET, 4095u);
    target_current_ma = adjust_value(target_current_ma, di, maximum,
                                     &current_digit);
    changed = true;
  }
  while (ds > 0) {
    /* Clockwise/numerically-increasing direction selects the voltage digit. */
    voltage_digit = next_digit(voltage_digit);
    --ds;
    changed = true;
  }
  while (ds < 0) {
    /* Counter-clockwise direction independently selects the current digit. */
    current_digit = next_digit(current_digit);
    ++ds;
    changed = true;
  }
  if (Encoders_TakePress(0u)) {
    uint32_t previous = target_voltage_mv;
    target_voltage_mv = 0u;
    protection_note_voltage_target(previous, target_voltage_mv);
    changed = true;
  }
  if (Encoders_TakePress(1u)) {
    if (protection_fault != PROTECTION_OK) {
      /* First press acknowledges the alarm but never restarts the output. */
      protection_clear();
      show_set_values = true;
    } else {
      show_set_values = !show_set_values;
      /* The middle encoder is the local output control: leaving the flashing
         set view applies the targets and enables output; returning to the set
         view disables output before the values are edited again. */
      output_enabled = !show_set_values;
      if (output_enabled) protection_note_output_enable();
    }
    changed = true;
  }
  if (Encoders_TakePress(2u)) {
    target_current_ma = 0u;
    changed = true;
  }
  if (changed) {
    apply_targets();
    refresh_display();
    log_state();
  }
}

static void service_measurements_and_display(uint32_t now)
{
  static uint32_t last_sample;
  static uint32_t last_display;
  if ((uint32_t)(now - last_sample) >= 50u) {
    last_sample = now;
    uint32_t voltage_sum = 0u;
    uint32_t current_sum = 0u;
    for (uint8_t i = 0u; i < 8u; ++i) {
      voltage_sum += adc_read_channel(ADC_CHANNEL_0);
      current_sum += adc_read_channel(ADC_CHANNEL_1);
    }
    uint32_t voltage_raw = (voltage_sum + 4u) / 8u;
    uint32_t current_raw = (current_sum + 4u) / 8u;

    actual_voltage_mv =
        Calibration_CodeToValue(CAL_VREAD, (uint16_t)voltage_raw);
    actual_current_ma =
        Calibration_CodeToValue(CAL_IREAD, (uint16_t)current_raw);
    actual_power_mw = (uint32_t)
        (((uint64_t)actual_voltage_mv * actual_current_ma + 500u) / 1000u);
    update_display_average();
    protection_evaluate(now);
    service_slow_trim(now);
    if (telemetry_enabled) emit_telemetry();
  }
  if ((uint32_t)(now - last_display) >= 50u) {
    last_display = now;
    refresh_display();
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* PD0/PD1 do not become GPIO until AFIO PD01_REMAP is set.  Do this before
     MX_GPIO_Init configures their EXTI lines, matching the already-correct
     SWJ_NOJTAG-before-PB4 sequence used by the working current encoder. */
  __HAL_AFIO_REMAP_PD01_ENABLE();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);
  (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1u);
  TM1640_Init();
  Encoders_Init();
  Calibration_Init();

  uint8_t dac_address = 0u;
  bool dac_found = MCP4728_Find(&hi2c1, &dac_address);
  app_dac_found = dac_found;
  app_dac_address = dac_address;
  char startup_line[80];
  if (dac_found)
  {
    snprintf(startup_line, sizeof(startup_line),
             "MCP4728 detected at I2C address 0x%02X\r\n", dac_address);
    uart_log(startup_line);
    set_control_codes(dac_address, 0u, 0u);
  }
  else
  {
    uart_log("ERROR: MCP4728 not detected at 0x60..0x67\r\n");
  }
  refresh_display();
  uart_log("PSU UI ready: ID/ZERO/ON/OFF/VSET/ISET/SET/READ/STATE/VIEW/TRIM/CAL/FWUPDATE\r\n");
  log_calibration();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    Encoders_Update(now);
    service_measurements_and_display(now);
    handle_encoders();
    poll_uart_commands();
    service_uart_tx();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
