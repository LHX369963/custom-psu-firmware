#ifndef MCP4728_H
#define MCP4728_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

bool MCP4728_Find(I2C_HandleTypeDef *i2c, uint8_t *address_7bit);
HAL_StatusTypeDef MCP4728_WriteFast(I2C_HandleTypeDef *i2c,
                                    uint8_t address_7bit,
                                    uint16_t channel_a,
                                    uint16_t channel_b,
                                    uint16_t channel_c,
                                    uint16_t channel_d);
HAL_StatusTypeDef MCP4728_WriteInternalRef2x(I2C_HandleTypeDef *i2c,
                                             uint8_t address_7bit,
                                             uint16_t channel_a,
                                             uint16_t channel_b,
                                             uint16_t channel_c,
                                             uint16_t channel_d);

#endif
