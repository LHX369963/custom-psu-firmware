#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32f103xb.h"

#define APP_BASE          0x08002000u
#define CALIBRATION_BASE  0x0800F800u
#define APP_CAPACITY      (CALIBRATION_BASE - APP_BASE)
#define FLASH_PAGE_BYTES  1024u
#define SRAM_START        0x20000000u
#define SRAM_END          0x20005000u
#define REQUEST_ADDRESS   0x20004FFCu
#define REQUEST_MAGIC     0x42544C31u

#define SOF0              0xA5u
#define SOF1              0x5Au
#define MAX_PAYLOAD       260u

enum {
  CMD_PING = 0x01,
  CMD_ERASE = 0x02,
  CMD_WRITE = 0x03,
  CMD_VERIFY = 0x04,
  CMD_BOOT = 0x05,
  CMD_INFO = 0x06
};

enum {
  STATUS_OK = 0,
  STATUS_BAD_COMMAND = 1,
  STATUS_BAD_LENGTH = 2,
  STATUS_BAD_RANGE = 3,
  STATUS_FLASH_ERROR = 4,
  STATUS_VERIFY_ERROR = 5,
  STATUS_NO_APPLICATION = 6
};

typedef struct {
  uint8_t command;
  uint8_t sequence;
  uint16_t length;
  uint8_t payload[MAX_PAYLOAD];
} Packet;

static uint32_t expected_size;
static uint32_t expected_crc;

void SystemInit(void)
{
  SCB->VTOR = 0x08000000u;
}

static void delay_ms(uint32_t milliseconds)
{
  SysTick->LOAD = 8000u - 1u;
  SysTick->VAL = 0u;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
  for (uint32_t i = 0; i < milliseconds; ++i) {
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0u) { }
  }
  SysTick->CTRL = 0u;
}

static void board_safe_and_uart_init(void)
{
  RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN |
                  RCC_APB2ENR_IOPBEN | RCC_APB2ENR_USART1EN;

  /* PB14/PB15: 2 MHz open-drain outputs, both asserted low. */
  GPIOB->BRR = (1u << 14) | (1u << 15);
  GPIOB->CRH = (GPIOB->CRH & ~((0xFu << 24) | (0xFu << 28))) |
               (0x6u << 24) | (0x6u << 28);

  /* PA9: alternate-function push-pull; PA10: floating input. */
  GPIOA->CRH = (GPIOA->CRH & ~((0xFu << 4) | (0xFu << 8))) |
               (0xBu << 4) | (0x4u << 8);
  USART1->BRR = 0x0341u; /* 9600 bit/s at the reset-state 8 MHz HSI. */
  USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void uart_put(uint8_t value)
{
  while ((USART1->SR & USART_SR_TXE) == 0u) { }
  USART1->DR = value;
}

static bool uart_get(uint8_t *value, uint32_t timeout)
{
  while (timeout-- != 0u) {
    if ((USART1->SR & USART_SR_RXNE) != 0u) {
      *value = (uint8_t)USART1->DR;
      return true;
    }
  }
  return false;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t size)
{
  while (size-- != 0u) {
    crc ^= *data++;
    for (uint8_t bit = 0; bit < 8u; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return crc;
}

static uint32_t get_u32(const uint8_t *data)
{
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void put_u32(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
  data[2] = (uint8_t)(value >> 16);
  data[3] = (uint8_t)(value >> 24);
}

static bool receive_packet(Packet *packet)
{
  uint8_t byte = 0u;
  do {
    if (!uart_get(&byte, 800000u)) return false;
  } while (byte != SOF0);
  if (!uart_get(&byte, 800000u) || byte != SOF1) return false;

  uint8_t header[4];
  for (size_t i = 0; i < sizeof(header); ++i) {
    if (!uart_get(&header[i], 800000u)) return false;
  }
  packet->command = header[0];
  packet->sequence = header[1];
  packet->length = (uint16_t)header[2] | ((uint16_t)header[3] << 8);
  if (packet->length > MAX_PAYLOAD) return false;
  for (uint16_t i = 0; i < packet->length; ++i) {
    if (!uart_get(&packet->payload[i], 800000u)) return false;
  }
  uint8_t received_crc_bytes[4];
  for (size_t i = 0; i < sizeof(received_crc_bytes); ++i) {
    if (!uart_get(&received_crc_bytes[i], 800000u)) return false;
  }
  uint32_t crc = crc32_update(0xFFFFFFFFu, header, sizeof(header));
  crc = crc32_update(crc, packet->payload, packet->length) ^ 0xFFFFFFFFu;
  return crc == get_u32(received_crc_bytes);
}

static void send_packet(uint8_t command, uint8_t sequence,
                        const uint8_t *payload, uint16_t length)
{
  uint8_t header[4] = {command, sequence, (uint8_t)length,
                       (uint8_t)(length >> 8)};
  uint32_t crc = crc32_update(0xFFFFFFFFu, header, sizeof(header));
  crc = crc32_update(crc, payload, length) ^ 0xFFFFFFFFu;
  uart_put(SOF0);
  uart_put(SOF1);
  for (size_t i = 0; i < sizeof(header); ++i) uart_put(header[i]);
  for (uint16_t i = 0; i < length; ++i) uart_put(payload[i]);
  for (uint8_t i = 0; i < 4u; ++i) uart_put((uint8_t)(crc >> (8u * i)));
  while ((USART1->SR & USART_SR_TC) == 0u) { }
}

static bool application_valid(void)
{
  uint32_t stack = *(const uint32_t *)APP_BASE;
  uint32_t reset = *(const uint32_t *)(APP_BASE + 4u);
  return stack >= SRAM_START && stack < SRAM_END && (stack & 3u) == 0u &&
         (reset & 1u) != 0u && (reset & ~1u) >= APP_BASE &&
         (reset & ~1u) < CALIBRATION_BASE;
}

static void jump_to_application(void)
{
  uint32_t stack = *(const uint32_t *)APP_BASE;
  uint32_t reset = *(const uint32_t *)(APP_BASE + 4u);
  __disable_irq();
  SysTick->CTRL = 0u;
  USART1->CR1 = 0u;
  RCC->APB2RSTR = RCC_APB2RSTR_USART1RST;
  RCC->APB2RSTR = 0u;
  SCB->VTOR = APP_BASE;
  __set_MSP(stack);
  /* PRIMASK is set above while the handoff state is changed.  A branch to an
     application's reset handler is not a hardware reset, so explicitly
     restore interrupt delivery before HAL starts SysTick. */
  __enable_irq();
  ((void (*)(void))reset)();
  for (;;) { }
}

static bool flash_wait(void)
{
  uint32_t timeout = 8000000u;
  while ((FLASH->SR & FLASH_SR_BSY) != 0u && timeout-- != 0u) { }
  return timeout != 0u &&
         (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0u;
}

static void flash_unlock(void)
{
  if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
    FLASH->KEYR = FLASH_KEY1;
    FLASH->KEYR = FLASH_KEY2;
  }
}

static bool flash_erase(uint32_t size)
{
  uint32_t pages = (size + FLASH_PAGE_BYTES - 1u) / FLASH_PAGE_BYTES;
  flash_unlock();
  FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
  for (uint32_t page = 0; page < pages; ++page) {
    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = APP_BASE + page * FLASH_PAGE_BYTES;
    FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;
    if (!flash_wait()) {
      FLASH->CR = FLASH_CR_LOCK;
      return false;
    }
    FLASH->SR = FLASH_SR_EOP;
  }
  FLASH->CR = FLASH_CR_LOCK;
  return true;
}

static bool flash_write(uint32_t offset, const uint8_t *data, uint32_t size)
{
  flash_unlock();
  FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
  for (uint32_t i = 0; i < size; i += 2u) {
    uint16_t value = data[i];
    if (i + 1u < size) value |= (uint16_t)data[i + 1u] << 8;
    FLASH->CR = FLASH_CR_PG;
    *(volatile uint16_t *)(APP_BASE + offset + i) = value;
    if (!flash_wait() || *(const uint16_t *)(APP_BASE + offset + i) != value) {
      FLASH->CR = FLASH_CR_LOCK;
      return false;
    }
    FLASH->SR = FLASH_SR_EOP;
  }
  FLASH->CR = FLASH_CR_LOCK;
  return true;
}

static uint32_t application_crc(uint32_t size)
{
  return crc32_update(0xFFFFFFFFu, (const uint8_t *)APP_BASE, size) ^
         0xFFFFFFFFu;
}

static uint8_t handle_packet(const Packet *request, uint8_t *reply,
                             uint16_t *reply_length)
{
  *reply_length = 1u;
  switch (request->command) {
    case CMD_PING:
      return request->length == 0u ? STATUS_OK : STATUS_BAD_LENGTH;
    case CMD_INFO:
      if (request->length != 0u) return STATUS_BAD_LENGTH;
      reply[1] = 1u;
      put_u32(&reply[2], APP_BASE);
      put_u32(&reply[6], APP_CAPACITY);
      put_u32(&reply[10], CALIBRATION_BASE);
      *reply_length = 14u;
      return STATUS_OK;
    case CMD_ERASE: {
      if (request->length != 8u) return STATUS_BAD_LENGTH;
      uint32_t size = get_u32(request->payload);
      if (size < 8u || size > APP_CAPACITY) return STATUS_BAD_RANGE;
      expected_size = size;
      expected_crc = get_u32(&request->payload[4]);
      return flash_erase(size) ? STATUS_OK : STATUS_FLASH_ERROR;
    }
    case CMD_WRITE: {
      if (request->length < 5u) return STATUS_BAD_LENGTH;
      uint32_t offset = get_u32(request->payload);
      uint32_t size = request->length - 4u;
      if ((offset & 1u) != 0u || expected_size == 0u ||
          offset >= expected_size || size > expected_size - offset)
        return STATUS_BAD_RANGE;
      return flash_write(offset, &request->payload[4], size) ?
             STATUS_OK : STATUS_FLASH_ERROR;
    }
    case CMD_VERIFY: {
      if (request->length != 8u) return STATUS_BAD_LENGTH;
      uint32_t size = get_u32(request->payload);
      uint32_t crc = get_u32(&request->payload[4]);
      uint32_t actual = size <= APP_CAPACITY ? application_crc(size) : 0u;
      put_u32(&reply[1], actual);
      *reply_length = 5u;
      return size == expected_size && crc == expected_crc && crc == actual &&
             application_valid() ? STATUS_OK : STATUS_VERIFY_ERROR;
    }
    case CMD_BOOT:
      if (request->length != 0u) return STATUS_BAD_LENGTH;
      return application_valid() ? STATUS_OK : STATUS_NO_APPLICATION;
    default:
      return STATUS_BAD_COMMAND;
  }
}

int main(void)
{
  bool requested = *(volatile uint32_t *)REQUEST_ADDRESS == REQUEST_MAGIC;
  *(volatile uint32_t *)REQUEST_ADDRESS = 0u;
  board_safe_and_uart_init();

  if (!requested && application_valid()) {
    delay_ms(250u);
    jump_to_application();
  }

  Packet request;
  uint8_t reply[MAX_PAYLOAD + 1u];
  uint8_t previous_command = 0u;
  uint8_t previous_sequence = 0u;
  uint16_t previous_reply_length = 0u;
  bool have_previous = false;
  for (;;) {
    if (!receive_packet(&request)) continue;
    /* A response may be lost on the slow optocoupler link.  Re-send the cached
       response without repeating a Flash operation when the host retries. */
    if (have_previous && request.command == previous_command &&
        request.sequence == previous_sequence) {
      send_packet((uint8_t)(request.command | 0x80u), request.sequence,
                  reply, previous_reply_length);
      continue;
    }
    uint16_t reply_length = 0u;
    reply[0] = handle_packet(&request, reply, &reply_length);
    previous_command = request.command;
    previous_sequence = request.sequence;
    previous_reply_length = reply_length;
    have_previous = true;
    send_packet((uint8_t)(request.command | 0x80u), request.sequence,
                reply, reply_length);
    if (request.command == CMD_BOOT && reply[0] == STATUS_OK) {
      delay_ms(20u);
      jump_to_application();
    }
  }
}
