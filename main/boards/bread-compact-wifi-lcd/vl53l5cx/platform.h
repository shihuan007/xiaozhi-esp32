#pragma once

#include <stdint.h>
#include <string.h>
#include "driver/i2c_master.h"

// 仅保留每区 1 个目标，显著压缩 VL53L5CX_ResultsData 内存占用
#ifndef VL53L5CX_NB_TARGET_PER_ZONE
#define VL53L5CX_NB_TARGET_PER_ZONE  1U
#endif

typedef struct {
    uint16_t address;                  // ST ULD 8位地址 (默认 0x52)
    i2c_master_dev_handle_t i2c_dev;   // 挂载在共享 I2C_NUM_0 上的设备句柄
} VL53L5CX_Platform;

#ifdef __cplusplus
extern "C" {
#endif

// 兼容 ST 官方 stm32-vl53l5cx (无前缀版本)
uint8_t RdByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value);
uint8_t WrByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
uint8_t Reset_Sensor(VL53L5CX_Platform* p_platform);
void SwapBuffer(uint8_t* buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform* p_platform, uint32_t TimeMs);

// 兼容 ST 独立包 STSW-IMG023 ULD v2.x (VL53L5CX_ 前缀版本)
uint8_t VL53L5CX_RdByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value);
uint8_t VL53L5CX_WrByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value);
uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform* p_platform);
void VL53L5CX_SwapBuffer(uint8_t* buffer, uint16_t size);
uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform* p_platform, uint32_t TimeMs);

#ifdef __cplusplus
}
#endif
