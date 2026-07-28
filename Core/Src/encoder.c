#include "encoder.h"

#include "main.h"

typedef struct {
  GPIO_TypeDef *a_port;
  uint16_t a_pin;
  GPIO_TypeDef *b_port;
  uint16_t b_pin;
  GPIO_TypeDef *sw_port;
  uint16_t sw_pin;
  volatile uint8_t ab;
  volatile int8_t quarter;
  volatile int16_t delta;
  uint8_t sw_count;
  bool sw_down;
  bool press;
} Encoder;

static Encoder encoders[3] = {
  {ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_GPIO_Port, ENC1_B_Pin,
   ENC1_SW_GPIO_Port, ENC1_SW_Pin},
  {ENC2_A_GPIO_Port, ENC2_A_Pin, ENC2_B_GPIO_Port, ENC2_B_Pin,
   ENC2_SW_GPIO_Port, ENC2_SW_Pin},
  {ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_GPIO_Port, ENC3_B_Pin,
   ENC3_SW_GPIO_Port, ENC3_SW_Pin},
};

static uint32_t last_scan;
static volatile bool initialized;
static const int8_t transition[16] = {
   0, -1,  1,  0,  1,  0,  0, -1,
  -1,  0,  0,  1,  0,  1, -1,  0
};

static uint8_t read_ab(const Encoder *e)
{
  uint8_t a = HAL_GPIO_ReadPin(e->a_port, e->a_pin) == GPIO_PIN_SET;
  uint8_t b = HAL_GPIO_ReadPin(e->b_port, e->b_pin) == GPIO_PIN_SET;
  return (uint8_t)((a << 1) | b);
}

static void decode_transition(Encoder *e)
{
  uint8_t next = read_ab(e);
  e->quarter += transition[(e->ab << 2) | next];
  e->ab = next;
  if (e->quarter >= 4) {
    e->delta++;
    e->quarter = 0;
  } else if (e->quarter <= -4) {
    e->delta--;
    e->quarter = 0;
  }
}

void Encoders_Init(void)
{
  for (uint8_t i = 0; i < 3; ++i) {
    encoders[i].ab = read_ab(&encoders[i]);
    encoders[i].sw_down =
        HAL_GPIO_ReadPin(encoders[i].sw_port, encoders[i].sw_pin) == GPIO_PIN_RESET;
    encoders[i].sw_count = encoders[i].sw_down ? 20u : 0u;
  }
  last_scan = HAL_GetTick();
  initialized = true;
}

void Encoders_Tick1ms(void)
{
  if (!initialized) return;

  /* Encoder 1 uses the oscillator-special-function pins PD0 and PC15.
     Their EXTI setup is valid on the bench, but unlike the ordinary GPIO
     pins used by the working current encoder it has not produced reliable
     quadrature callbacks.  Sample this one encoder from the fixed 1 ms
     SysTick ISR instead of the variable-duration application loop. */
  decode_transition(&encoders[0]);
}

void Encoders_Update(uint32_t now_ms)
{
  if (now_ms == last_scan) return;
  last_scan = now_ms;

  for (uint8_t i = 0; i < 3; ++i) {
    Encoder *e = &encoders[i];
    bool raw_down =
        HAL_GPIO_ReadPin(e->sw_port, e->sw_pin) == GPIO_PIN_RESET;
    if (raw_down) {
      if (e->sw_count < 20u) e->sw_count++;
    } else if (e->sw_count > 0u) {
      e->sw_count--;
    }
    if (!e->sw_down && e->sw_count == 20u) {
      e->sw_down = true;
      e->press = true;
    } else if (e->sw_down && e->sw_count == 0u) {
      e->sw_down = false;
    }
  }
}

int16_t Encoders_TakeDelta(uint8_t index)
{
  if (index >= 3u) return 0;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  /* Board mechanics make the original logical direction feel reversed. */
  int16_t value = (int16_t)-encoders[index].delta;
  encoders[index].delta = 0;
  if (primask == 0u) __enable_irq();
  return value;
}

bool Encoders_TakePress(uint8_t index)
{
  if (index >= 3u) return false;
  bool value = encoders[index].press;
  encoders[index].press = false;
  return value;
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
  /* Encoder 1 is decoded by Encoders_Tick1ms(). */
  for (uint8_t i = 1u; i < 3u; ++i) {
    Encoder *e = &encoders[i];
    if (gpio_pin != e->a_pin && gpio_pin != e->b_pin) continue;

    decode_transition(e);
    break;
  }
}
