/*
 * File: vl53l1.h
 * Author: Burak Ozdemir
 * Created: 2026-03-27
 * Description: VL53L1X driver interface for ESP-IDF
 */

#ifndef VL53L1_H
#define VL53L1_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c.h"

#define VL53L1_I2C_PORT                I2C_NUM_0
#define VL53L1_I2C_SDA_PIN             GPIO_NUM_21
#define VL53L1_I2C_SCL_PIN             GPIO_NUM_20
#define VL53L1_I2C_FREQ_HZ             100000
#define VL53L1_I2C_TIMEOUT_MS          100

#define VL53L1_I2C_ADDRESS             0x29

#define VL53L1_REG_SOFT_RESET          0x0000
#define VL53L1_REG_MODEL_ID            0x010F
#define VL53L1_REG_GPIO_MUX_CTRL       0x0030
#define VL53L1_REG_GPIO_STATUS         0x0031
#define VL53L1_REG_OUTER_OFFSET        0x0022
#define VL53L1_REG_PART_TO_PART_OFFSET 0x001E
#define VL53L1_REG_CONFIG_START        0x002D
#define VL53L1_REG_INTERRUPT_CLEAR     0x0086
#define VL53L1_REG_MODE_START          0x0087
#define VL53L1_REG_RESULT_BLOCK        0x0089

#define VL53L1_MODEL_ID_VALUE          0xEACC
#define VL53L1_MODE_START_RANGING      0x40
#define VL53L1_MODE_STOP_RANGING       0x00
#define VL53L1_MEASURE_TIMEOUT_MS      500

typedef enum
{
    VL53L1_STATUS_OK = 0,
    VL53L1_STATUS_ERROR,
    VL53L1_STATUS_TIMEOUT,
    VL53L1_STATUS_INVALID_ARG,
    VL53L1_STATUS_DEVICE_NOT_FOUND,
    VL53L1_STATUS_ID_MISMATCH,
    VL53L1_STATUS_NOT_READY
} VL53L1_Status_t;

typedef enum
{
    VL53L1_INIT_STEP_PROBE = 0,
    VL53L1_INIT_STEP_RESET,
    VL53L1_INIT_STEP_ID,
    VL53L1_INIT_STEP_CONFIG,
    VL53L1_INIT_STEP_DONE,
    VL53L1_INIT_STEP_FAIL
} VL53L1_InitStep_t;

typedef struct
{
    i2c_port_t port;
    uint8_t address;
    bool is_initialized;
    bool is_ranging;
    uint16_t model_id;
    uint16_t outer_offset;
    uint16_t part_to_part_offset;
} VL53L1_Device_t;

esp_err_t vl53l1_i2c_init(VL53L1_Device_t *device);
VL53L1_Status_t vl53l1_init(VL53L1_Device_t *device);
VL53L1_Status_t vl53l1_start_ranging(VL53L1_Device_t *device);
VL53L1_Status_t vl53l1_stop_ranging(VL53L1_Device_t *device);
VL53L1_Status_t vl53l1_read_distance_mm(VL53L1_Device_t *device, uint16_t *distance_mm);

#endif