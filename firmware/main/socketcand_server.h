// firmware/main/socketcand_server.h
// ─────────────────────────────────────────────────────────────────────────
// Public interface for the socketcand TCP server.
// Only main.c includes this to start the server.
// Internal implementation details are hidden in socketcand_server.c.
// ─────────────────────────────────────────────────────────────────────────
#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define SOCKETCAND_PORT  29536  // standard socketcand TCP port
#define MAX_CLIENTS      4      // max simultaneous Python connections

// Start the TCP server.
// Creates two internal FreeRTOS tasks:
//   accept_task:    blocks on accept(), adds new clients
//   broadcast_task: reads queue, sends frames to all clients
// tx_queue: frames pushed here by pad tasks are broadcast to clients
void socketcand_server_start(QueueHandle_t tx_queue);
