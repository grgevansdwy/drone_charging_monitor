#pragma once
#include "can_frame.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// pad_config_t struct
typedef struct {
    uint8_t pad_id;    // which pad: 0, 1, 2, or 3
    QueueHandle_t tx_queue;  // the shared queue to the TCP server
} pad_config_t;

// Start 4 tasks
void pad_sim_init(QueueHandle_t tx_queue);
// inject fault function
void pad_sim_inject_fault(uint8_t pad_id, uint8_t fault_type);