#include "vl53l1.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG "APP"

void app_main(void)
{
    VL53L1_Device_t sensor = {0};
    uint16_t distance_mm = 0;

    ESP_LOGI(TAG, "Application start");

    esp_err_t ret = vl53l1_i2c_init(&sensor);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C init failed: 0x%x", ret);
        return;
    }

    VL53L1_Status_t status = vl53l1_init(&sensor);
    if (status != VL53L1_STATUS_OK) {
        ESP_LOGE(TAG, "Sensor init failed: %d", (int)status);
        return;
    }

    status = vl53l1_start_ranging(&sensor);
    if (status != VL53L1_STATUS_OK) {
        ESP_LOGE(TAG, "Start ranging failed: %d", (int)status);
        return;
    }

    while (1) {
        status = vl53l1_read_distance_mm(&sensor, &distance_mm);

        if (status == VL53L1_STATUS_OK) {
            ESP_LOGI(TAG, "Distance = %u mm", (unsigned)distance_mm);
        } else if (status == VL53L1_STATUS_TIMEOUT) {
            ESP_LOGW(TAG, "Measurement timeout");
        } else {
            ESP_LOGE(TAG, "Measurement failed: %d", (int)status);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}