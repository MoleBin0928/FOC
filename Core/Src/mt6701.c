#include "mt6701.h"
#include "spi.h"

#define MT6701_CS_PORT       GPIOA
#define MT6701_CS_PIN        GPIO_PIN_4
#define MT6701_SPI_TIMEOUT   5U

/* MagnTek MT6701 Rev.1.8, section 7.8.2: x^6+x+1, MSB first,
 * 18 data bits, initial remainder 0, no final inversion. */
static uint8_t MT6701_CRC6(uint32_t payload)
{
    uint8_t crc = 0;
    int bit;

    for (bit = 17; bit >= 0; --bit)
    {
        uint8_t feedback = (uint8_t)(((payload >> bit) ^ (crc >> 5)) & 1U);
        crc = (uint8_t)((crc << 1) & 0x3FU);
        if (feedback != 0U)
        {
            crc ^= 0x03U;
        }
    }
    return crc;
}

/* At 72 MHz, 32 NOPs alone take >=444 ns. This also exceeds the
 * 100 ns CS setup and half-clock CS hold at SPI1's 2.25 MHz clock. */
static void MT6701_CSDelay(void)
{
    uint32_t i;
    for (i = 0; i < 32U; ++i)
    {
        __NOP();
    }
}

void MT6701_Init(void)
{
    HAL_GPIO_WritePin(MT6701_CS_PORT, MT6701_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(50U); /* Datasheet power-up maximum: 32 ms. */
}

MT6701_Result MT6701_DecodeFrame(uint32_t frame, MT6701_Data *data)
{
    if (data == NULL)
    {
        return MT6701_BAD_ARGUMENT;
    }

    data->frame = frame & 0xFFFFFFUL;
    data->angle_raw = (uint16_t)(data->frame >> 10);
    data->angle_deg = (float)data->angle_raw * (360.0f / 16384.0f);
    data->field_status = (uint8_t)((data->frame >> 6) & 0x03U);
    data->push_detected = (uint8_t)((data->frame >> 8) & 1U);
    data->loss_of_track = (uint8_t)((data->frame >> 9) & 1U);
    data->crc_received = (uint8_t)(data->frame & 0x3FU);
    data->crc_calculated = MT6701_CRC6(data->frame >> 6);
    data->crc_ok = (uint8_t)(data->crc_received == data->crc_calculated);
    data->valid = 0U;
    data->spi_status = HAL_OK;

    if (data->crc_ok == 0U)
    {
        return MT6701_CRC_ERROR;
    }
    if (data->field_status != 0U || data->loss_of_track != 0U)
    {
        return MT6701_MAGNETIC_ERROR;
    }

    data->valid = 1U;
    return MT6701_OK;
}

MT6701_Result MT6701_Read(MT6701_Data *data)
{
    const uint8_t tx[3] = {0U, 0U, 0U}; /* SSI has no command/address phase. */
    uint8_t rx[3] = {0U, 0U, 0U};
    HAL_StatusTypeDef status;
    uint32_t frame;

    if (data == NULL)
    {
        return MT6701_BAD_ARGUMENT;
    }

    HAL_GPIO_WritePin(MT6701_CS_PORT, MT6701_CS_PIN, GPIO_PIN_RESET);
    MT6701_CSDelay();
    status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 3U, MT6701_SPI_TIMEOUT);
    MT6701_CSDelay();
    HAL_GPIO_WritePin(MT6701_CS_PORT, MT6701_CS_PIN, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        *data = (MT6701_Data){0};
        data->spi_status = status;
        return MT6701_SPI_ERROR;
    }

    frame = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
    return MT6701_DecodeFrame(frame, data);
}
