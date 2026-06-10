// ─────────────────────────────────────────────────────────────────────────
// Contains: state enum, flag constants, 8-byte telemetry struct,
//           queue frame wrapper, CAN ID macros, function declarations.
// ─────────────────────────────────────────────────────────────────────────

#pragma once
#include <stdint.h>
#include <stdbool.h>

// ------ State Machine enum -------
typedef enum {
    PAD_EMPTY       = 0,
    PAD_DOCKING     = 1,
    PAD_CHARGING_CC = 2,
    PAD_CHARGING_CV = 3,
    PAD_FULL        = 4,
    PAD_FAULT       = 5,
    PAD_RECOVERING  = 6,
} pad_state_t;

// ------ Fault Flag -------
#define FLAG_FAULT          (1 << 0)  // bit 0: general fault active
#define FLAG_RECOVERING     (1 << 1)  // bit 1: in recovery process
#define FLAG_DRONE_PRESENT  (1 << 2)  // bit 2: drone is on pad
#define FLAG_OVERCURRENT    (1 << 3)  // bit 3: overcurrent fault
#define FLAG_OVERTEMP       (1 << 4)  // bit 4: overtemperature fault
#define FLAG_MISALIGN       (1 << 5)  // bit 5: misalignment fault

// ------ CAN 8 bytes data structure -------
typedef struct __attribute__((packed)) {
    uint16_t voltage_mv;    // bytes 0-1: millivolts. 48200 = 48.200V
    uint16_t current_ma;    // bytes 2-3: milliamps.  5000  = 5.000A
    uint8_t  soc;           // byte  4:   0-100 percent
    uint8_t  pad_state;     // byte  5:   pad_state_t enum value
    uint8_t  alignment_mm;  // byte  6:   0=perfect, 80=max misalignment
    uint8_t  flags;         // byte  7:   FLAG_* bitmask
} pad_telemetry_t;

// Verify at compile time: this will cause a compile error if wrong
_Static_assert(sizeof(pad_telemetry_t) == 8, "pad_telemetry_t must be 8 bytes");

// ------- CAN Frame --------
typedef struct{
    uint32_t can_id; // 29-bit address
    uint8_t dlc;   // data length code
    pad_telemetry_t data;   // the 8 bytes payload
} can_frame_t;

// ── CAN ID helpers ────────────────────────────────────────────────────────
// PAD_CAN_ID(0) = 0x10010000
// PAD_CAN_ID(1) = 0x10010001
// PAD_CAN_ID(2) = 0x10010002
// PAD_CAN_ID(3) = 0x10010003
#define PAD_CAN_BASE  0x10010000UL
#define PAD_CAN_ID(n) (PAD_CAN_BASE | (uint32_t)(n))

// ── Function declarations ─────────────────────────────────────────────────
int  format_socketcand_frame(const can_frame_t *frame, float ts,
                              char *out, int out_len);
bool parse_socketcand_command(const char *msg, char *cmd_out,
                               uint32_t *can_id_out,
                               uint8_t  *data_out,
                               int      *dlc_out);
