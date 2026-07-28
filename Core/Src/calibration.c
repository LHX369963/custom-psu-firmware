#include "calibration.h"

#include <stddef.h>
#include <string.h>

#include "stm32f1xx_hal.h"

#define CAL_MAGIC          0x434C4150u /* "PALC", little-endian */
#define CAL_VERSION        2u
#define CAL_SCALE          1000000ll
#define CAL_SLOT_SIZE      1024u
#define CAL_SLOT0_ADDRESS  0x0800F800u
#define CAL_SLOT1_ADDRESS  0x0800FC00u

typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t sequence;
  CalibrationLinear channel[CAL_CHANNEL_COUNT];
  uint32_t reserved[4];
  uint32_t crc;
} CalibrationRecord;

_Static_assert(sizeof(CalibrationRecord) <= CAL_SLOT_SIZE,
               "calibration record must fit one flash page");

static const CalibrationLinear defaults[CAL_CHANNEL_COUNT] = {
  [CAL_VSET]  = {5879654, -155195000},
  [CAL_ISET]  = {2116561, -425870519},
  /* Nominal fallback for the corrected 4.7 k / 47 k PA0 divider. Each unit
     should still receive its own measured coefficients in reserved Flash. */
  [CAL_VREAD] = {11488118,   15115267},
  /* Nominal fallback for R17 = 470 ohm (AD8221 gain about 106.1). The
     1.5 kohm prototype used about 9.12 mA/code; gain scaling predicts
     about 2.92 mA/code here. Per-unit bench calibration remains preferred. */
  [CAL_IREAD] = {2915080,   13291512},
};

static CalibrationRecord active;
static bool stored;
static uint32_t active_slot = CAL_SLOT0_ADDRESS;

static uint32_t crc32(const void *data, size_t length)
{
  const uint8_t *bytes = data;
  uint32_t crc = 0xffffffffu;
  while (length-- != 0u) {
    crc ^= *bytes++;
    for (uint8_t bit = 0u; bit < 8u; ++bit) {
      crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
  }
  return ~crc;
}

static bool parameters_valid(const CalibrationRecord *record)
{
  if (record->magic != CAL_MAGIC ||
      record->version != CAL_VERSION ||
      record->size != sizeof(*record)) {
    return false;
  }
  if (record->crc != crc32(record, offsetof(CalibrationRecord, crc))) {
    return false;
  }
  for (uint8_t i = 0u; i < CAL_CHANNEL_COUNT; ++i) {
    if (record->channel[i].gain <= 0 ||
        record->channel[i].gain > 50000000) {
      return false;
    }
  }
  return true;
}

static void make_defaults(CalibrationRecord *record)
{
  memset(record, 0, sizeof(*record));
  record->magic = CAL_MAGIC;
  record->version = CAL_VERSION;
  record->size = sizeof(*record);
  memcpy(record->channel, defaults, sizeof(defaults));
  record->crc = crc32(record, offsetof(CalibrationRecord, crc));
}

void Calibration_Init(void)
{
  if (!Calibration_Load()) {
    make_defaults(&active);
    stored = false;
    active_slot = CAL_SLOT0_ADDRESS;
  }
}

const CalibrationLinear *Calibration_Get(CalibrationChannel channel)
{
  if (channel >= CAL_CHANNEL_COUNT) return NULL;
  return &active.channel[channel];
}

bool Calibration_Set(CalibrationChannel channel, int32_t gain, int32_t offset)
{
  if (channel >= CAL_CHANNEL_COUNT || gain <= 0 || gain > 50000000) {
    return false;
  }
  active.channel[channel].gain = gain;
  active.channel[channel].offset = offset;
  active.crc = crc32(&active, offsetof(CalibrationRecord, crc));
  stored = false;
  return true;
}

void Calibration_UseDefaults(void)
{
  uint32_t sequence = active.sequence;
  make_defaults(&active);
  active.sequence = sequence;
  active.crc = crc32(&active, offsetof(CalibrationRecord, crc));
  stored = false;
}

bool Calibration_Load(void)
{
  const CalibrationRecord *slot0 = (const CalibrationRecord *)CAL_SLOT0_ADDRESS;
  const CalibrationRecord *slot1 = (const CalibrationRecord *)CAL_SLOT1_ADDRESS;
  bool valid0 = parameters_valid(slot0);
  bool valid1 = parameters_valid(slot1);

  if (!valid0 && !valid1) return false;
  if (valid1 && (!valid0 || slot1->sequence > slot0->sequence)) {
    memcpy(&active, slot1, sizeof(active));
    active_slot = CAL_SLOT1_ADDRESS;
  } else {
    memcpy(&active, slot0, sizeof(active));
    active_slot = CAL_SLOT0_ADDRESS;
  }
  stored = true;
  return true;
}

bool Calibration_Save(void)
{
  uint32_t destination =
      active_slot == CAL_SLOT0_ADDRESS ? CAL_SLOT1_ADDRESS : CAL_SLOT0_ADDRESS;
  CalibrationRecord record = active;
  record.magic = CAL_MAGIC;
  record.version = CAL_VERSION;
  record.size = sizeof(record);
  record.sequence = active.sequence + 1u;
  record.crc = crc32(&record, offsetof(CalibrationRecord, crc));

  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0u;
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = destination;
  erase.NbPages = 1u;

  if (HAL_FLASH_Unlock() != HAL_OK) return false;
  bool ok = HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK;
  const uint16_t *halfword = (const uint16_t *)&record;
  for (uint32_t offset = 0u; ok && offset < sizeof(record); offset += 2u) {
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                           destination + offset,
                           halfword[offset / 2u]) == HAL_OK;
  }
  HAL_FLASH_Lock();

  const CalibrationRecord *written = (const CalibrationRecord *)destination;
  if (!ok || !parameters_valid(written) ||
      memcmp(written, &record, sizeof(record)) != 0) {
    return false;
  }
  active = record;
  active_slot = destination;
  stored = true;
  return true;
}

bool Calibration_IsStored(void)
{
  return stored;
}

uint32_t Calibration_Sequence(void)
{
  return active.sequence;
}

uint32_t Calibration_Crc(void)
{
  return active.crc;
}

static int64_t divide_rounded(int64_t numerator, int64_t denominator)
{
  if (numerator >= 0) return (numerator + denominator / 2) / denominator;
  return (numerator - denominator / 2) / denominator;
}

uint16_t Calibration_ValueToCode(CalibrationChannel channel, uint32_t value)
{
  if (channel >= CAL_CHANNEL_COUNT || value == 0u) return 0u;
  const CalibrationLinear *linear = &active.channel[channel];
  int64_t numerator = (int64_t)value * CAL_SCALE - linear->offset;
  int64_t code = divide_rounded(numerator, linear->gain);
  if (code <= 0) return 0u;
  if (code >= 4095) return 4095u;
  return (uint16_t)code;
}

uint32_t Calibration_CodeToValue(CalibrationChannel channel, uint16_t code)
{
  if (channel >= CAL_CHANNEL_COUNT || code == 0u) return 0u;
  const CalibrationLinear *linear = &active.channel[channel];
  int64_t scaled = (int64_t)code * linear->gain + linear->offset;
  int64_t value = divide_rounded(scaled, CAL_SCALE);
  return value <= 0 ? 0u : (uint32_t)value;
}
