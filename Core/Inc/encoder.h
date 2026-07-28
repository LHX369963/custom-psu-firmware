#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

void Encoders_Init(void);
void Encoders_Tick1ms(void);
void Encoders_Update(uint32_t now_ms);
int16_t Encoders_TakeDelta(uint8_t index);
bool Encoders_TakePress(uint8_t index);

#endif
