#include "platform.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define VL53L5CX_I2C_CHUNK_SIZE  256U
#define VL53L5CX_I2C_TIMEOUT_MS  200

uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
    if (!p_platform || !p_platform->i2c_dev || !p_values || size == 0) return 255;

    uint32_t offset = 0;
    while (offset < size) {
        uint32_t chunk = (size - offset > VL53L5CX_I2C_CHUNK_SIZE)
                             ? VL53L5CX_I2C_CHUNK_SIZE
                             : (size - offset);
        uint16_t reg = (uint16_t)(RegisterAdress + offset);
        uint8_t reg_buf[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };

        esp_err_t err = i2c_master_transmit_receive(
            p_platform->i2c_dev, reg_buf, sizeof(reg_buf),
            p_values + offset, chunk, VL53L5CX_I2C_TIMEOUT_MS);
        if (err != ESP_OK) return 1;
        offset += chunk;
    }
    return 0;
}

uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
    if (!p_platform || !p_platform->i2c_dev || !p_values || size == 0) return 255;

    uint8_t tx_buf[2 + VL53L5CX_I2C_CHUNK_SIZE];
    uint32_t offset = 0;
    while (offset < size) {
        uint32_t chunk = (size - offset > VL53L5CX_I2C_CHUNK_SIZE)
                             ? VL53L5CX_I2C_CHUNK_SIZE
                             : (size - offset);
        uint16_t reg = (uint16_t)(RegisterAdress + offset);
        tx_buf[0] = (uint8_t)(reg >> 8);
        tx_buf[1] = (uint8_t)(reg & 0xFF);
        memcpy(tx_buf + 2, p_values + offset, chunk);

        esp_err_t err = i2c_master_transmit(
            p_platform->i2c_dev, tx_buf, 2 + chunk, VL53L5CX_I2C_TIMEOUT_MS);
        if (err != ESP_OK) return 1;
        offset += chunk;
    }
    return 0;
}

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value) {
    return VL53L5CX_RdMulti(p_platform, RegisterAdress, p_value, 1);
}

uint8_t VL53L5CX_WrByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value) {
    return VL53L5CX_WrMulti(p_platform, RegisterAdress, &value, 1);
}

uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform* p_platform) {
    (void)p_platform;
    vTaskDelay(pdMS_TO_TICKS(10));
    return 0;
}

void VL53L5CX_SwapBuffer(uint8_t* buffer, uint16_t size) {
    for (uint16_t i = 0; i + 3 < size; i += 4) {
        uint8_t tmp0 = buffer[i];
        uint8_t tmp1 = buffer[i + 1];
        buffer[i]     = buffer[i + 3];
        buffer[i + 1] = buffer[i + 2];
        buffer[i + 2] = tmp1;
        buffer[i + 3] = tmp0;
    }
}

uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform* p_platform, uint32_t TimeMs) {
    (void)p_platform;
    if (TimeMs == 0) return 0;
    TickType_t ticks = pdMS_TO_TICKS(TimeMs);
    vTaskDelay(ticks > 0 ? ticks : 1);
    return 0;
}

// 无前缀别名封装（100% 兼容 STMicroelectronics/stm32-vl53l5cx）
uint8_t RdByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value) {
    return VL53L5CX_RdByte(p_platform, RegisterAdress, p_value);
}

uint8_t WrByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value) {
    return VL53L5CX_WrByte(p_platform, RegisterAdress, value);
}

uint8_t RdMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
    return VL53L5CX_RdMulti(p_platform, RegisterAdress, p_values, size);
}

uint8_t WrMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
    return VL53L5CX_WrMulti(p_platform, RegisterAdress, p_values, size);
}

uint8_t Reset_Sensor(VL53L5CX_Platform* p_platform) {
    return VL53L5CX_Reset_Sensor(p_platform);
}

void SwapBuffer(uint8_t* buffer, uint16_t size) {
    VL53L5CX_SwapBuffer(buffer, size);
}

uint8_t WaitMs(VL53L5CX_Platform* p_platform, uint32_t TimeMs) {
    return VL53L5CX_WaitMs(p_platform, TimeMs);
}
