#include "vl53l1.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG "VL53L1"

static const uint8_t g_vl53l1_default_config[] = {
    0x00,0x00,0x00,0x01,0x02,0x00,0x02,0x08,0x00,0x08,0x10,0x01,0x01,0x00,0x00,0x00,
    0x00,0xFF,0x00,0x0F,0x00,0x00,0x00,0x00,0x00,0x20,0x0B,0x00,0x00,0x02,0x0A,0x21,
    0x00,0x00,0x05,0x00,0x00,0x00,0x00,0xC8,0x00,0x00,0x38,0xFF,0x01,0x00,0x08,0x00,
    0x00,0x01,0xDB,0x0F,0x01,0xF1,0x0D,0x01,0x68,0x00,0x80,0x08,0xB8,0x00,0x00,0x00,
    0x00,0x0F,0x89,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x0F,0x0D,0x0E,0x0E,0x00,
    0x00,0x02,0xC7,0xFF,0x9B,0x00,0x00,0x00,0x01,0x01,0x40
};

static esp_err_t vl53l1_probe(const VL53L1_Device_t *device)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t vl53l1_write_u8(const VL53L1_Device_t *device, uint16_t reg, uint8_t value)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (reg >> 8) & 0xFF, true);
    i2c_master_write_byte(cmd, reg & 0xFF, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t vl53l1_write_buf(const VL53L1_Device_t *device, uint16_t reg, const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (reg >> 8) & 0xFF, true);
    i2c_master_write_byte(cmd, reg & 0xFF, true);
    i2c_master_write(cmd, (uint8_t *)buf, len, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t vl53l1_read_u8(const VL53L1_Device_t *device, uint16_t reg, uint8_t *value)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (reg >> 8) & 0xFF, true);
    i2c_master_write_byte(cmd, reg & 0xFF, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, value, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t vl53l1_read_u16(const VL53L1_Device_t *device, uint16_t reg, uint16_t *value)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buf[2] = {0};

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (reg >> 8) & 0xFF, true);
    i2c_master_write_byte(cmd, reg & 0xFF, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, buf, 2, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);

    if (ret == ESP_OK) {
        *value = ((uint16_t)buf[0] << 8) | buf[1];
    }

    return ret;
}

static esp_err_t vl53l1_read_buf(const VL53L1_Device_t *device, uint16_t reg, uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        return ESP_FAIL;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (reg >> 8) & 0xFF, true);
    i2c_master_write_byte(cmd, reg & 0xFF, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device->address << 1) | I2C_MASTER_READ, true);

    if (len > 1U) {
        i2c_master_read(cmd, buf, len - 1U, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(cmd, &buf[len - 1U], I2C_MASTER_NACK);

    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(
        device->port,
        cmd,
        pdMS_TO_TICKS(VL53L1_I2C_TIMEOUT_MS)
    );

    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t vl53l1_is_data_ready(const VL53L1_Device_t *device, bool *is_ready)
{
    if (is_ready == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t mux_ctrl = 0;
    uint8_t gpio_status = 0;

    esp_err_t ret = vl53l1_read_u8(device, VL53L1_REG_GPIO_MUX_CTRL, &mux_ctrl);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vl53l1_read_u8(device, VL53L1_REG_GPIO_STATUS, &gpio_status);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t interrupt_polarity = (mux_ctrl & 0x10U) ? 0U : 1U;
    *is_ready = ((gpio_status & 0x01U) == interrupt_polarity);

    return ESP_OK;
}

static esp_err_t vl53l1_clear_interrupt(const VL53L1_Device_t *device)
{
    return vl53l1_write_u8(device, VL53L1_REG_INTERRUPT_CLEAR, 0x01);
}

esp_err_t vl53l1_i2c_init(VL53L1_Device_t *device)
{
    if (device == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_config_t config = {0};
    config.mode = I2C_MODE_MASTER;
    config.sda_io_num = VL53L1_I2C_SDA_PIN;
    config.sda_pullup_en = GPIO_PULLUP_ENABLE;
    config.scl_io_num = VL53L1_I2C_SCL_PIN;
    config.scl_pullup_en = GPIO_PULLUP_ENABLE;
    config.master.clk_speed = VL53L1_I2C_FREQ_HZ;

#if ESP_IDF_VERSION_MAJOR >= 5
    config.clk_flags = 0;
#endif

    device->port = VL53L1_I2C_PORT;
    device->address = VL53L1_I2C_ADDRESS;
    device->is_initialized = false;
    device->is_ranging = false;
    device->model_id = 0;
    device->outer_offset = 0;
    device->part_to_part_offset = 0;

    esp_err_t ret = i2c_param_config(device->port, &config);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_driver_install(device->port, config.mode, 0, 0, 0);
    if (ret == ESP_OK || ret == ESP_ERR_INVALID_STATE) {
        return ESP_OK;
    }

    return ret;
}

VL53L1_Status_t vl53l1_init(VL53L1_Device_t *device)
{
    if (device == NULL) {
        return VL53L1_STATUS_INVALID_ARG;
    }

    VL53L1_InitStep_t step = VL53L1_INIT_STEP_PROBE;
    uint8_t retry = 0;

    while (step != VL53L1_INIT_STEP_DONE && step != VL53L1_INIT_STEP_FAIL) {
        switch (step) {
            case VL53L1_INIT_STEP_PROBE:
                ESP_LOGI(TAG, "INIT: probe");
                step = (vl53l1_probe(device) == ESP_OK) ? VL53L1_INIT_STEP_RESET : VL53L1_INIT_STEP_FAIL;
                break;

            case VL53L1_INIT_STEP_RESET:
                ESP_LOGI(TAG, "INIT: reset");
                if (vl53l1_write_u8(device, VL53L1_REG_SOFT_RESET, 0x00) != ESP_OK) {
                    step = VL53L1_INIT_STEP_FAIL;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(100));
                if (vl53l1_write_u8(device, VL53L1_REG_SOFT_RESET, 0x01) != ESP_OK) {
                    step = VL53L1_INIT_STEP_FAIL;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(5));
                retry = 0;
                step = VL53L1_INIT_STEP_ID;
                break;

            case VL53L1_INIT_STEP_ID:
                if (vl53l1_read_u16(device, VL53L1_REG_MODEL_ID, &device->model_id) == ESP_OK) {
                    ESP_LOGI(TAG, "INIT: modelId = 0x%04X", device->model_id);
                    step = (device->model_id == VL53L1_MODEL_ID_VALUE) ? VL53L1_INIT_STEP_CONFIG : VL53L1_INIT_STEP_FAIL;
                } else {
                    retry++;
                    if (retry > 30U) {
                        step = VL53L1_INIT_STEP_FAIL;
                    } else {
                        vTaskDelay(pdMS_TO_TICKS(20));
                    }
                }
                break;

            case VL53L1_INIT_STEP_CONFIG:
                ESP_LOGI(TAG, "INIT: config");
                if (vl53l1_write_buf(device, VL53L1_REG_CONFIG_START,
                                     g_vl53l1_default_config,
                                     sizeof(g_vl53l1_default_config)) != ESP_OK) {
                    step = VL53L1_INIT_STEP_FAIL;
                    break;
                }

                if (vl53l1_read_u16(device, VL53L1_REG_OUTER_OFFSET, &device->outer_offset) != ESP_OK) {
                    step = VL53L1_INIT_STEP_FAIL;
                    break;
                }

                device->part_to_part_offset = (uint16_t)(device->outer_offset * 4U);

                uint8_t offset_buf[2] = {
                    (uint8_t)(device->part_to_part_offset >> 8),
                    (uint8_t)(device->part_to_part_offset & 0xFF)
                };

                if (vl53l1_write_buf(device, VL53L1_REG_PART_TO_PART_OFFSET, offset_buf, 2) != ESP_OK) {
                    step = VL53L1_INIT_STEP_FAIL;
                    break;
                }

                step = VL53L1_INIT_STEP_DONE;
                break;

            case VL53L1_INIT_STEP_DONE:
            case VL53L1_INIT_STEP_FAIL:
            default:
                break;
        }
    }

    if (step == VL53L1_INIT_STEP_DONE) {
        device->is_initialized = true;
        ESP_LOGI(TAG, "INIT: OK");
        return VL53L1_STATUS_OK;
    }

    ESP_LOGE(TAG, "INIT: FAIL");

    if (device->model_id != 0U && device->model_id != VL53L1_MODEL_ID_VALUE) {
        return VL53L1_STATUS_ID_MISMATCH;
    }

    return VL53L1_STATUS_ERROR;
}

VL53L1_Status_t vl53l1_start_ranging(VL53L1_Device_t *device)
{
    if (device == NULL) {
        return VL53L1_STATUS_INVALID_ARG;
    }

    if (!device->is_initialized) {
        return VL53L1_STATUS_NOT_READY;
    }

    ESP_LOGI(TAG, "MEAS: start");

    esp_err_t ret = vl53l1_write_u8(device, VL53L1_REG_MODE_START, VL53L1_MODE_START_RANGING);
    if (ret != ESP_OK) {
        return VL53L1_STATUS_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    ret = vl53l1_clear_interrupt(device);
    if (ret != ESP_OK) {
        return VL53L1_STATUS_ERROR;
    }

    device->is_ranging = true;
    return VL53L1_STATUS_OK;
}

VL53L1_Status_t vl53l1_stop_ranging(VL53L1_Device_t *device)
{
    if (device == NULL) {
        return VL53L1_STATUS_INVALID_ARG;
    }

    ESP_LOGI(TAG, "MEAS: stop");

    esp_err_t ret = vl53l1_write_u8(device, VL53L1_REG_MODE_START, VL53L1_MODE_STOP_RANGING);
    if (ret != ESP_OK) {
        return VL53L1_STATUS_ERROR;
    }

    device->is_ranging = false;
    return VL53L1_STATUS_OK;
}

VL53L1_Status_t vl53l1_read_distance_mm(VL53L1_Device_t *device, uint16_t *distance_mm)
{
    if (device == NULL || distance_mm == NULL) {
        return VL53L1_STATUS_INVALID_ARG;
    }

    if (!device->is_initialized || !device->is_ranging) {
        return VL53L1_STATUS_NOT_READY;
    }

    bool is_ready = false;
    uint32_t wait_ms = 0;

    while (wait_ms < VL53L1_MEASURE_TIMEOUT_MS) {
        esp_err_t ret = vl53l1_is_data_ready(device, &is_ready);
        if (ret != ESP_OK) {
            return VL53L1_STATUS_ERROR;
        }

        if (is_ready) {
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(5));
        wait_ms += 5U;
    }

    if (!is_ready) {
        return VL53L1_STATUS_TIMEOUT;
    }

    uint8_t result_block[17] = {0};

    esp_err_t ret = vl53l1_read_buf(device, VL53L1_REG_RESULT_BLOCK, result_block, sizeof(result_block));
    if (ret != ESP_OK) {
        return VL53L1_STATUS_ERROR;
    }

    *distance_mm = ((uint16_t)result_block[13] << 8) | result_block[14];

    ret = vl53l1_clear_interrupt(device);
    if (ret != ESP_OK) {
        return VL53L1_STATUS_ERROR;
    }

    return VL53L1_STATUS_OK;
}