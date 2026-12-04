#ifndef MT6701_H
#define MT6701_H

#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MT6701_OK = 0,
    MT6701_SPI_ERROR,
    MT6701_CRC_ERROR,
    MT6701_MAGNETIC_ERROR,
    MT6701_BAD_ARGUMENT
} MT6701_Result;

typedef struct
{
    uint32_t frame;
    uint16_t angle_raw;        /* 0..16383, single-turn mechanical angle */
    float angle_deg;           /* 0 <= angle < 360 */
    uint8_t field_status;      /* 0 normal, 1 strong, 2 weak, 3 reserved */
    uint8_t push_detected;
    uint8_t loss_of_track;
    uint8_t crc_received;
    uint8_t crc_calculated;
    uint8_t crc_ok;
    uint8_t valid;             /* CRC OK and no field/tracking fault */
    HAL_StatusTypeDef spi_status;
} MT6701_Data;

/* SPI1: PA5=CLK, PA6=DO; PA4=CSN. Call after MX_GPIO/SPI1_Init. */
void MT6701_Init(void);

/* Blocking, bounded read for the main loop; do not call from a FOC ISR. */
MT6701_Result MT6701_Read(MT6701_Data *data);

/* Decode a 24-bit SSI frame: angle[23:10], status[9:6], CRC[5:0]. */
MT6701_Result MT6701_DecodeFrame(uint32_t frame, MT6701_Data *data);

#ifdef __cplusplus
}
#endif

#endif
