#ifndef TM1640_H
#define TM1640_H

#include <stdbool.h>
#include <stdint.h>

void TM1640_Init(void);
void TM1640_SetStatusLeds(bool cv_green, bool cc_red);
void TM1640_SetMeasurements(uint32_t voltage_mv, uint32_t current_ma,
                            uint32_t power_mw, bool cv_green, bool cc_red);
void TM1640_SetMeasurementsMasked(uint32_t voltage_mv, uint32_t current_ma,
                                  uint32_t power_mw, bool show_set_label,
                                  bool cv_green, bool cc_red,
                                  uint16_t blank_grid_mask);
void TM1640_SetRaw(const uint8_t *data, uint32_t count);
void TM1640_SetError(bool visible);
void TM1640_DisplayOff(void);

#endif
