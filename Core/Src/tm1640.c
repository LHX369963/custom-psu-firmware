#include "tm1640.h"

#include <stdint.h>
#include <string.h>

#include "main.h"

#define TM1640_SEG5_MASK       (1u << 4)
#define TM1640_GRID10_INDEX    9u
#define TM1640_GRID11_INDEX    10u

static uint8_t display_ram[16];
static const uint8_t digits[10] = {
  0x3fu, 0x06u, 0x5bu, 0x4fu, 0x66u,
  0x6du, 0x7du, 0x07u, 0x7fu, 0x6fu
};

static void tm1640_delay(void)
{
  for (volatile uint32_t i = 0; i < 16u; ++i)
  {
    __NOP();
  }
}

static void din(GPIO_PinState state)
{
  HAL_GPIO_WritePin(TM1640_DIN_GPIO_Port, TM1640_DIN_Pin, state);
}

static void clk(GPIO_PinState state)
{
  HAL_GPIO_WritePin(TM1640_CLK_GPIO_Port, TM1640_CLK_Pin, state);
}

static void tm1640_start(void)
{
  din(GPIO_PIN_SET);
  clk(GPIO_PIN_SET);
  tm1640_delay();
  din(GPIO_PIN_RESET);
  tm1640_delay();
}

static void tm1640_stop(void)
{
  clk(GPIO_PIN_RESET);
  din(GPIO_PIN_RESET);
  tm1640_delay();
  clk(GPIO_PIN_SET);
  tm1640_delay();
  din(GPIO_PIN_SET);
  tm1640_delay();
}

static void tm1640_write_byte(uint8_t value)
{
  for (uint32_t bit = 0; bit < 8u; ++bit)
  {
    clk(GPIO_PIN_RESET);
    din((value & 0x01u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    tm1640_delay();
    clk(GPIO_PIN_SET);
    tm1640_delay();
    value >>= 1;
  }
}

static void tm1640_command(uint8_t command)
{
  tm1640_start();
  tm1640_write_byte(command);
  tm1640_stop();
}

static void tm1640_flush(void)
{
  /* Normal mode, automatically increment the display address. */
  tm1640_command(0x40u);

  tm1640_start();
  tm1640_write_byte(0xC0u);
  for (uint32_t i = 0; i < sizeof(display_ram); ++i)
  {
    tm1640_write_byte(display_ram[i]);
  }
  tm1640_stop();
}

void TM1640_Init(void)
{
  din(GPIO_PIN_SET);
  clk(GPIO_PIN_SET);
  HAL_Delay(2);

  /* The data sheet requires clearing display RAM before enabling output. */
  memset(display_ram, 0, sizeof(display_ram));
  tm1640_flush();

  /* Display on, minimum 1/16 pulse width. */
  tm1640_command(0x88u);
}

void TM1640_SetStatusLeds(bool cv_green, bool cc_red)
{
  display_ram[TM1640_GRID10_INDEX] =
      cv_green ? TM1640_SEG5_MASK : 0u;
  display_ram[TM1640_GRID11_INDEX] =
      cc_red ? TM1640_SEG5_MASK : 0u;
  tm1640_flush();
}

static void format_three(uint8_t offset, uint32_t milli_units)
{
  uint32_t shown;
  uint8_t decimal_digit;

  if (milli_units < 10000u) {
    shown = (milli_units + 5u) / 10u;       /* x.xx */
    decimal_digit = 0u;
  } else if (milli_units < 100000u) {
    shown = (milli_units + 50u) / 100u;     /* xx.x */
    decimal_digit = 1u;
  } else {
    shown = (milli_units + 500u) / 1000u;   /* xxx */
    decimal_digit = 3u;
  }
  if (shown > 999u) shown = 999u;

  display_ram[offset] = digits[(shown / 100u) % 10u];
  display_ram[offset + 1u] = digits[(shown / 10u) % 10u];
  display_ram[offset + 2u] = digits[shown % 10u];
  if (decimal_digit < 3u) display_ram[offset + decimal_digit] |= 0x80u;
}

void TM1640_SetMeasurements(uint32_t voltage_mv, uint32_t current_ma,
                            uint32_t power_mw, bool cv_green, bool cc_red)
{
  TM1640_SetMeasurementsMasked(voltage_mv, current_ma, power_mw, false,
                               cv_green, cc_red, 0u);
}

void TM1640_SetMeasurementsMasked(uint32_t voltage_mv, uint32_t current_ma,
                                  uint32_t power_mw, bool show_set_label,
                                  bool cv_green, bool cc_red,
                                  uint16_t blank_grid_mask)
{
  memset(display_ram, 0, sizeof(display_ram));
  format_three(0u, voltage_mv);
  format_three(3u, current_ma);
  if (show_set_label) {
    display_ram[6] = 0x6du; /* S */
    display_ram[7] = 0x79u; /* E */
    display_ram[8] = 0x78u; /* t */
  } else {
    format_three(6u, power_mw);
  }
  for (uint8_t i = 0u; i < 9u; ++i) {
    if ((blank_grid_mask & (1u << i)) != 0u) display_ram[i] = 0u;
  }
  display_ram[TM1640_GRID10_INDEX] = cv_green ? TM1640_SEG5_MASK : 0u;
  display_ram[TM1640_GRID11_INDEX] = cc_red ? TM1640_SEG5_MASK : 0u;
  tm1640_flush();
}

void TM1640_SetRaw(const uint8_t *data, uint32_t count)
{
  if (count > sizeof(display_ram))
  {
    count = sizeof(display_ram);
  }
  memset(display_ram, 0, sizeof(display_ram));
  memcpy(display_ram, data, count);
  tm1640_flush();
}

void TM1640_SetError(bool visible)
{
  memset(display_ram, 0, sizeof(display_ram));
  if (visible) {
    for (uint8_t offset = 0u; offset < 9u; offset += 3u) {
      display_ram[offset] = 0x79u;      /* E */
      display_ram[offset + 1u] = 0x50u; /* r */
      display_ram[offset + 2u] = 0x50u; /* r */
    }
  }
  tm1640_flush();
}

void TM1640_DisplayOff(void)
{
  memset(display_ram, 0, sizeof(display_ram));
  tm1640_flush();
  tm1640_command(0x80u);
}
