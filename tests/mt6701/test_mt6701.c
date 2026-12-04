#include "mt6701.h"
#include "spi.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

GPIO_TypeDef test_gpioa;
SPI_HandleTypeDef hspi1;
static GPIO_PinState cs = GPIO_PIN_SET;
static HAL_StatusTypeDef transfer_result;
static uint32_t transfer_frame;
static unsigned transfer_count;
static uint32_t delay_ms;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    assert(port == GPIOA && pin == GPIO_PIN_4);
    cs = state;
}

void HAL_Delay(uint32_t delay)
{
    delay_ms = delay;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *handle,
    const uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout)
{
    assert(handle == &hspi1 && cs == GPIO_PIN_RESET);
    assert(size == 3 && timeout == 5);
    assert(tx[0] == 0 && tx[1] == 0 && tx[2] == 0);
    ++transfer_count;
    rx[0] = (uint8_t)(transfer_frame >> 16);
    rx[1] = (uint8_t)(transfer_frame >> 8);
    rx[2] = (uint8_t)transfer_frame;
    return transfer_result;
}

/* Independent reference: polynomial long division of payload*x^6 by x^6+x+1. */
static uint32_t make_frame(uint32_t payload)
{
    uint32_t remainder = payload << 6;
    int bit;
    for (bit = 23; bit >= 6; --bit)
    {
        if ((remainder & (1UL << bit)) != 0)
        {
            remainder ^= 0x43UL << (bit - 6);
        }
    }
    return (payload << 6) | remainder;
}

int main(void)
{
    MT6701_Data data;
    uint32_t payload;
    int bit;

    for (payload = 0; payload < (1UL << 18); ++payload)
    {
        MT6701_Result result = MT6701_DecodeFrame(make_frame(payload), &data);
        unsigned healthy = ((payload & 3U) == 0U && (payload & 8U) == 0U);
        assert(data.angle_raw == payload >> 4);
        assert(data.field_status == (payload & 3U));
        assert(data.push_detected == ((payload >> 2) & 1U));
        assert(data.loss_of_track == ((payload >> 3) & 1U));
        assert(data.crc_ok && data.valid == healthy);
        assert(result == (healthy ? MT6701_OK : MT6701_MAGNETIC_ERROR));
    }

    /* Every one-bit corruption in this representative frame must fail CRC. */
    for (bit = 0; bit < 24; ++bit)
    {
        assert(MT6701_DecodeFrame(make_frame(0x12340) ^ (1UL << bit), &data)
               == MT6701_CRC_ERROR);
        assert(!data.valid && !data.crc_ok);
    }

    MT6701_Init();
    assert(cs == GPIO_PIN_SET && delay_ms >= 32);
    transfer_frame = make_frame(4096UL << 4);
    transfer_result = HAL_OK;
    assert(MT6701_Read(&data) == MT6701_OK);
    assert(cs == GPIO_PIN_SET && fabsf(data.angle_deg - 90.0f) < 0.001f);

    transfer_frame = make_frame(16383UL << 4);
    assert(MT6701_Read(&data) == MT6701_OK);
    assert(data.angle_raw == 16383 && data.angle_deg < 360.0f);
    transfer_frame = 0; /* Valid zero angle is allowed, though a stuck-low wire is indistinguishable. */
    assert(MT6701_Read(&data) == MT6701_OK && data.angle_raw == 0);

    transfer_result = HAL_TIMEOUT;
    assert(MT6701_Read(&data) == MT6701_SPI_ERROR);
    assert(cs == GPIO_PIN_SET && !data.valid && data.spi_status == HAL_TIMEOUT);
    transfer_result = HAL_BUSY;
    assert(MT6701_Read(&data) == MT6701_SPI_ERROR && cs == GPIO_PIN_SET);
    assert(!data.valid && data.spi_status == HAL_BUSY);
    {
        unsigned previous_count = transfer_count;
        assert(MT6701_Read(NULL) == MT6701_BAD_ARGUMENT);
        assert(MT6701_DecodeFrame(0, NULL) == MT6701_BAD_ARGUMENT);
        assert(transfer_count == previous_count);
    }
    puts("PASS: all 262144 payloads, 24 single-bit corruptions, angle boundaries, CS and timeout handling.");
    return 0;
}
