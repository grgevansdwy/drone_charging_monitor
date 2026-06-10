// firmware/main/socketcand_server.c
// ─────────────────────────────────────────────────────────────────────────
// Implements the socketcand TCP server with two FreeRTOS tasks:
//
// accept_task:    socket->bind->listen->accept loop.
//                Sends < hi > on new connection.
//                Adds client fd to client_fds[].
//
// broadcast_task: reads can_frame_t from queue,
//                 formats as socketcand ASCII,
//                 sends to all clients via broadcast().

//                 Also processes incoming commands from clients.
// ─────────────────────────────────────────────────────────────────────────
#include "socketcand_server.h"
#include "can_frame.h"
#include "pad_sim.h"
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

static const char *TAG = "server";
static int           client_fds[MAX_CLIENTS];
static int           n_clients = 0;
static QueueHandle_t s_queue;

// broadcast — sends msg to every connected client.
// Iterates in REVERSE so we can safely remove disconnected clients
// by swapping with the last element without skipping any.
static void broadcast(const char *msg, int len) {
    for (int i = n_clients - 1; i >= 0; i--) {
        if (send(client_fds[i], msg, len, 0) <= 0) {
            ESP_LOGI(TAG, "client fd=%d gone", client_fds[i]);
            close(client_fds[i]);
            // Swap with last and shrink — O(1) removal
            client_fds[i] = client_fds[--n_clients];
        }
    }
}

// process_commands — reads any pending commands from one client.
// Uses MSG_DONTWAIT so recv() returns immediately if no data,
// preventing broadcast_task from blocking on a slow client.
static void process_commands(int fd, int client_idx) {
    // Per-client receive buffers — static so they persist between calls
    static char bufs[MAX_CLIENTS][512];
    static int  lens[MAX_CLIENTS];
    char tmp[128];
    int n = recv(fd, tmp, sizeof(tmp)-1, MSG_DONTWAIT);
    if (n <= 0) return;  // no data or error
    tmp[n] = 0;
    if (lens[client_idx] + n < (int)sizeof(bufs[0])) {
        memcpy(bufs[client_idx] + lens[client_idx], tmp, n);
        lens[client_idx] += n;
    }
    // Process all complete messages (ending with '>')
    char *end;
    while ((end=(char*)memchr(bufs[client_idx],'>', lens[client_idx]))) {
        char msg[256] = {0};
        int mlen = (int)(end - bufs[client_idx]) + 1;
        if (mlen < (int)sizeof(msg)) memcpy(msg, bufs[client_idx], mlen);
        lens[client_idx] -= mlen;
        memmove(bufs[client_idx], bufs[client_idx]+mlen, lens[client_idx]);
        char cmd[32]={0}; uint32_t cid=0; uint8_t data[8]={0}; int dlc=0;
        parse_socketcand_command(msg, cmd, &cid, data, &dlc);
        if      (strcmp(cmd,"open")==0)    send(fd,"< ok >",7,0);
        else if (strcmp(cmd,"rawmode")==0) {/* start streaming */}
        else if (strcmp(cmd,"echo")==0)    send(fd,"< echo >",9,0);
        else if (strcmp(cmd,"send")==0 && dlc>=2) {
            // Fault injection: lower byte of CAN ID = pad_id
            pad_sim_inject_fault(cid & 0x0F, data[0]);
        }
    }
}

// broadcast_task — runs forever, reads queue, sends to clients
static void broadcast_task(void *param) {
    char buf[160];
    while (1) {
        can_frame_t frame;
        if (xQueueReceive(s_queue, &frame, pdMS_TO_TICKS(200))) {
            float ts = (float)esp_timer_get_time() / 1000000.0f;
            int len = format_socketcand_frame(&frame, ts, buf, sizeof(buf));
            if (len > 0 && n_clients > 0) broadcast(buf, len);
        }
        for (int i = 0; i < n_clients; i++) process_commands(client_fds[i], i);
    }
}

// accept_task — runs forever, waits for new clients
static void accept_task(void *param) {
    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(SOCKETCAND_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY)
    };
    bind(sfd, (struct sockaddr*)&addr, sizeof(addr));
    listen(sfd, 5);
    ESP_LOGI(TAG, "Listening on port %d (Wi-Fi)", SOCKETCAND_PORT);
    while (1) {
        int cfd = accept(sfd, NULL, NULL);
        if (cfd < 0) continue;
        if (n_clients < MAX_CLIENTS) {
            client_fds[n_clients++] = cfd;
            send(cfd, "< hi >", 7, 0);
            ESP_LOGI(TAG, "client fd=%d total=%d", cfd, n_clients);
        } else {
            send(cfd, "< error full >", 14, 0);
            close(cfd);
        }
    }
}


void socketcand_server_start(QueueHandle_t tx_queue) {
    s_queue = tx_queue;
    xTaskCreate(accept_task,    "sc_accept",    4096, NULL, 6, NULL);
    xTaskCreate(broadcast_task, "sc_broadcast", 4096, NULL, 5, NULL);
}

