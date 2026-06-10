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
    p->state_timer+=DT; // add by 100ms in current state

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
        return;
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
            // Change state after 2 seconds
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
            p->alignment_mm -= 8.0f;
            p->voltage = 40.0f;
            p->current = (80.0f - p->alignment_mm) / 80 * 0.3f;
            if(p->alignment_mm <= 0) p->alignment_mm = 0; //minimum is 0

            if(p->alignment_mm <= 0 && p->state_timer > 1.0){
                p->state = PAD_CHARGING_CC;
                p->current = 0.0f;
                p->voltage = 40.0f;
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d CC start", p->pad_id);
            }
            break;

        case PAD_CHARGING_CC: 
            p->current = 5.0f;
            p->soc += 80.0f / 120.0f; //80% in 120 ticks
            p->voltage = 40.0f + (p->soc / 80.0f) * 16.0f;
            if(p->soc >=80.0f){
                p->state = PAD_CHARGING_CV;
                p->soc = 80.0f;
                p->voltage = 58.4f;
                p->state_timer = 0.0;
                ESP_LOGI(TAG, "Pad %d CV start", p->pad_id);
            }
            break;
            
        case PAD_CHARGING_CV:
            p->voltage = 58.4f;
            p->current = 5.0f * expf(-0.5f * p->state_timer);
            if(p->current < 0.1f) p->current = 0.1f; //minimum 0.1A
            p->soc += 20.0f / 60.0f; // 20% in 60 ticks
            if(p->soc >= 100.0f){
                p->soc = 100.0f;
                p->current = 0.0f;
                p->voltage = 58.4f; 
                p->state = PAD_FULL;
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d FULL", p->pad_id);
            }
            break;

        case PAD_FULL:
            p->voltage = 58.4f; 
            p->current = 0.0f; 
            p->soc = 100.0f;
            if(p->state_timer > 3.0f){
                p->state = PAD_EMPTY;
                p->flags = 0; 
                p->soc = 0.0f; 
                p->voltage = 0.0f;
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d EMPTY (departed)", p->pad_id);
            }
            break;

        case PAD_FAULT:
            p->current = 0.0f;
            if(p->state_timer>5.0f){
                p->state = PAD_RECOVERING;
                p->flags = (p->flags & ~FLAG_FAULT) | FLAG_RECOVERING;
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d RECOVERING", p->pad_id);
            }
            break;

        case PAD_RECOVERING: 
            if(p->state_timer > 3.0f){
                p->state = PAD_CHARGING_CC;
                p->flags &= ~(FLAG_RECOVERING|FLAG_OVERCURRENT|
                          FLAG_OVERTEMP|FLAG_MISALIGN);
                p->state_timer = 0.0f;
                ESP_LOGI(TAG, "Pad %d recovered, back to CC", p->pad_id);
            }
            break;
    }
}

// Convert pad_runtime_t to can_frame_t
static can_frame_t build_frame(const pad_runtime_t *p){
    can_frame_t f;
    f.can_id = PAD_CAN_ID(p->pad_id);
    f.dlc = 8;
    f.data.voltage_mv = (uint16_t) (p->voltage * 1000.0f); 
    f.data.current_ma = (uint16_t) (p->current * 1000.0f);    
    f.data.soc = (uint8_t) (p->soc);        
    f.data.pad_state = (uint8_t) (p->state);   
    f.data.alignment_mm = (uint8_t) (p->alignment_mm);
    f.data.flags = p->flags;
    return f;
}

// pad task - run by xtaskcreate
static void pad_task(void* param){
    pad_config_t *cfg = (pad_config_t*) param;
    // figure out which pad
    pad_runtime_t *p = &pad_states[cfg->pad_id];
    memset(p, 0, sizeof(*p)); // Zero out the runtime state
    p->pad_id = cfg->pad_id;
    p->state  = PAD_EMPTY;
    vTaskDelay(pdMS_TO_TICKS(cfg->pad_id * 3000));
    while(1){
        // simulating drone pad
        tick_pad(p);
        // convert c struct (runtime) to a CAN frame
        can_frame_t frame = build_frame(p);
        // send to TCP (send to python)
        xQueueSend(cfg->tx_queue, &frame, 0);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// initiate pad_sim
void pad_sim_init(QueueHandle_t tx_queue){
    static pad_config_t configs[4];
    for(int i=0; i<4; i++){
        configs[i].pad_id = i;
        configs[i].tx_queue = tx_queue;
        char name[12];
        snprintf(name, sizeof(name), "pad_%d", i);
        xTaskCreate(pad_task, name, 4096, &configs[i], 5, NULL);
    }
    ESP_LOGI(TAG, "4 pad tasks created"); 
}
    
// sim inject fault will be send from socketcand
void pad_sim_inject_fault(uint8_t pad_id, uint8_t fault_type) {
    if (pad_id >= 4) return;
    pad_states[pad_id].fault_type   = fault_type;
    pad_states[pad_id].inject_fault = true;
    ESP_LOGI(TAG, "Fault queued pad=%d type=%d", pad_id, fault_type);
}


