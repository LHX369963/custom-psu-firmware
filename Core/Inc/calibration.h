#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  CAL_VSET = 0,
  CAL_ISET,
  CAL_VREAD,
  CAL_IREAD,
  CAL_CHANNEL_COUNT
} CalibrationChannel;

typedef struct {
  int32_t gain;
  int32_t offset;
} CalibrationLinear;

void Calibration_Init(void);
const CalibrationLinear *Calibration_Get(CalibrationChannel channel);
bool Calibration_Set(CalibrationChannel channel, int32_t gain, int32_t offset);
void Calibration_UseDefaults(void);
bool Calibration_Load(void);
bool Calibration_Save(void);
bool Calibration_IsStored(void);
uint32_t Calibration_Sequence(void);
uint32_t Calibration_Crc(void);

uint16_t Calibration_ValueToCode(CalibrationChannel channel, uint32_t value);
uint32_t Calibration_CodeToValue(CalibrationChannel channel, uint16_t code);

#endif
