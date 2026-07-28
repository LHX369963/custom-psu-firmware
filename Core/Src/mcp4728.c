#include "mcp4728.h"

bool MCP4728_Find(I2C_HandleTypeDef *i2c, uint8_t *address_7bit)
{
  for (uint8_t address = 0x60u; address <= 0x67u; ++address)
  {
    if (HAL_I2C_IsDeviceReady(i2c, (uint16_t)(address << 1), 3u, 20u)
        == HAL_OK)
    {
      *address_7bit = address;
      return true;
    }
  }
  return false;
}

HAL_StatusTypeDef MCP4728_WriteFast(I2C_HandleTypeDef *i2c,
                                    uint8_t address_7bit,
                                    uint16_t channel_a,
                                    uint16_t channel_b,
                                    uint16_t channel_c,
                                    uint16_t channel_d)
{
  const uint16_t value[4] = {
    channel_a & 0x0fffu,
    channel_b & 0x0fffu,
    channel_c & 0x0fffu,
    channel_d & 0x0fffu,
  };
  uint8_t data[8];

  /* Fast Write: external VDD reference, normal mode, update all channels.
     This only changes volatile input registers and never writes EEPROM. */
  for (uint32_t channel = 0; channel < 4u; ++channel)
  {
    data[channel * 2u] = (uint8_t)(value[channel] >> 8);
    data[channel * 2u + 1u] = (uint8_t)value[channel];
  }

  return HAL_I2C_Master_Transmit(i2c, (uint16_t)(address_7bit << 1),
                                data, sizeof(data), 100u);
}

HAL_StatusTypeDef MCP4728_WriteInternalRef2x(I2C_HandleTypeDef *i2c,
                                             uint8_t address_7bit,
                                             uint16_t channel_a,
                                             uint16_t channel_b,
                                             uint16_t channel_c,
                                             uint16_t channel_d)
{
  const uint16_t value[4] = {
    channel_a & 0x0fffu,
    channel_b & 0x0fffu,
    channel_c & 0x0fffu,
    channel_d & 0x0fffu,
  };
  uint8_t data[12];

  /* Volatile Multi-Write. For each channel:
     byte 1: 01000 + DAC1:DAC0 + UDAC=0
     byte 2: VREF=1, PD=00, gain=1, D11:D8
     byte 3: D7:D0
     This selects the internal 2.048 V reference and x2 gain without
     touching EEPROM. LDAC is tied low, so each output updates on ACK. */
  for (uint32_t channel = 0; channel < 4u; ++channel)
  {
    data[channel * 3u] = (uint8_t)(0x40u | (channel << 1));
    data[channel * 3u + 1u] =
        (uint8_t)(0x90u | ((value[channel] >> 8) & 0x0fu));
    data[channel * 3u + 2u] = (uint8_t)value[channel];
  }

  return HAL_I2C_Master_Transmit(i2c, (uint16_t)(address_7bit << 1),
                                data, sizeof(data), 100u);
}
