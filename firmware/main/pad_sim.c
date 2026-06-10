#include "pad_sim.h"
#include <math.h>             // for expf() — exponential decay in CV charging
#include <string.h>           // for memset()
#include "esp_log.h"          // for ESP_LOGI() — print to serial console
#include "esp_timer.h"        // for time-related stuff
#include "freertos/task.h"    // for vTaskDelay, xTaskCreate

static const char* TAG = "pad";

typedef struct {
    uint8_t     pad_id;
    pad_state_t state;
    float       voltage;       // current voltage in volts
    float       current;       // current in amps
    float       soc;           // state of charge 0.0-100.0
    float       alignment_mm;  // 0=perfect, 80=maximum
    uint8_t     flags;         // FLAG_* bitmask
    float       state_timer;   // seconds elapsed in current state
                               // resets to 0.0 on every state change
    // Fault injection — written by socketcand_server via pad_sim_inject_fault()
    // volatile: prevents compiler from caching in register
    // (two different tasks access these fields)
    volatile bool    inject_fault;
    volatile uint8_t fault_type;
} pad_runtime_t;

// Four pad simulations (static)
static pad_runtime_t pad_states[4];

static void tick_pad(pad_runtime_t *p){
    const float DT = 0.1f; // 100ms time
    p->state_timer+=DT // add by 100ms in current state

    // Fault Check
    if(p->inject_fault){
        p->inject_fault = false;
        p->current = 0.0f; // turn off current when fault
        p->state = PAD_FAULT;
        // Set drone is in the pad and general fault
        p->flags |= FLAG_FAULT | FLAG_DRONE_PRESENT;
        if (p->fault_type == 3) p->flags |= FLAG_OVERCURRENT;
        if (p->fault_type == 4) p->flags |= FLAG_OVERTEMP;
        if (p->fault_type == 5) p->flags |= FLAG_MISALIGN;
        p->state_timer = 0.0f;
        ESP_LOGI(TAG, "Pad %d FAULT type=%d", p->pad_id, p->fault_type);
    }

    switch(p->state){
        // No drone / No charging
        case PAD_EMPTY:
            p->voltage = 0.0f;
            p->current = 0.0f;
            p->state = PAD_EMPTY;
            p->soc = 0.0f;
            p->alignment_mm=0.0f;
            p->flags = 0;
            // Changae state after 2 seconds
            if(p->state_timer > 2.0){
                p->state = PAD_DOCKING;
                p->alignment_mm = 80.0f;
                p->flags |= FLAG_DRONE_PRESENT;
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d DOCKING", p->pad_id);
            }
            break;

        case PAD_DOCKING:
            // every 100ms, alignmetn get 8mm closer
            p->alignment_mm -= 8;
            p->voltage = 40.0f;
            p->current = (80.0f - p->alignment_mm) / 80 * 0.3f;
            if(p->alignment_mm <= 0) p->alignment_mm = 0; //minimum is 0

            if(p->alignment <= 0 | p->state_timer > 1.0){
                p->state = PAD_CHARGING_CC;
                p->current = 0.0f;
                p->voltage = 40.0f
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d CC start", p->pad_id);
            }
            break;

        case PAD_CHARGING_CC: 
            p->current = 5.0f;
            p->soc = 80.0f / 120.0f; //80% in 120 ticks
            p->voltage = 40.0f + (p->soc / 80.0f) * 16.0f;
            if(p->soc >=80.0f){
                p->state = PAD_CHARGING_CV
                p->state_timer = 0.0
            }
            
        
    }
}

