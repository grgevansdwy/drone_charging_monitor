#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "protocol_examples_common.h"  // provides example_connect()
#include "can_frame.h" //
#include "pad_sim.h" //
#include "socketcand_server.h" //


static const char* TAG = "main";

void app_main(void){
    ESP_LOGI(TAG, "=== Drone Charging Station Monitor ===");
    ESP_LOGI(TAG, "Board: ESP32-S3-DevKit, Transport: Wi-Fi");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS corrupt — erasing and reinitialising");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // TCP / IP Stack + Connect Wifi
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());
    ESP_LOGI(TAG, "Wi-Fi connected — check IP above");


    // FreeRTOS Queue
    QueueHandle_t can_queue = xQueueCreate(40, sizeof(can_frame_t));
    if (!can_queue) {
        ESP_LOGE(TAG, "Queue creation failed — insufficient RAM");
        return;
    }
    ESP_LOGI(TAG, "Queue created: depth=40 item=%d bytes",
             sizeof(can_frame_t));

    // Start Server
    socketcand_server_start(can_queue);

    // Pad simulation
    pad_sim_init(can_queue);

    ESP_LOGI(TAG, "All tasks running. Connect Python to port 29536.");

    
    vTaskDelay(pdMS_TO_TICKS(1000));    // 1000ms delay
}