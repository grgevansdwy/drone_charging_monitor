// ─────────────────────────────────────────────────────────────────────────
// Implements frame formatting and command parsing
// format_socketcand_frame: struct → ASCII string for TCP
// parse_socketcand_command: ASCII string from client → structured command
// ─────────────────────────────────────────────────────────────────────────

#include "can_frame.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

// format_socketcand_frame
// Converts a can_frame_t struct into a socketcand ASCII frame string.
//
// Input:  frame = {can_id:0x10010002, dlc:8, data:{...8 bytes...}}
//         ts    = 23.424242 (seconds since boot)
//         out   = output buffer
//         out_len = size of output buffer
//
// Output: "< frame 10010002 23.424242 FF3C805002040101 >"
//
// Returns: number of bytes that would be written (>= out_len means truncated), or negative on encoding error

int format_socketcand_frame(const can_frame_t *frame, float ts, char* out, int out_len){
    // step 1 : convert binary to hex
    const uint8_t* ptr = (const uint8_t*)&frame->data;
    char hex[20] = {0}; // 8 bytes -> 16 + safety margin

    // put each data byte as 2 character HEX
    for(int i=0; i<frame->dlc && i<8; i++){
        char tmp[3];
        snprintf(tmp, sizeof(tmp), "%02X", ptr[i]);
        strncat(hex, tmp, sizeof(hex)-strlen(hex)-1);
    }

    return snprintf(out, out_len, "< frame %08lX %.6f %s >", 
        (unsigned long)frame->can_id,(double)ts, hex);
}

// parse_socketcand_command
// Parses an incoming client command string.
//
// Handles these commands:
//   < open can0 >    → cmd_out = "open"
//   < rawmode >      → cmd_out = "rawmode"
//   < echo >         → cmd_out = "echo"
//   < send 10010002 2 0400 > → cmd_out="send", can_id=0x10010002,
//                               dlc=2, data={0x04,0x00}
//
// Returns: true if parsing succeeded, false if msg is malformed
bool parse_socketcand_command(const char *msg, char *cmd_out,
                               uint32_t *can_id_out,
                               uint8_t  *data_out,
                               int      *dlc_out){
    // check if msg or cmd_out is null
    if(!msg || !cmd_out) return false;

    const char* start = strchr(msg, '<');
    const char* end = strchr(msg, '>');
    // check if both valid
    if(!start || !end || start >= end) return false;
    
    char buf[256] = {0};
    int len = end-start-1; // not include the < and >
    // check length
    if(len<=0 || len >= (int)sizeof(buf)) return false;
    strncpy(buf, start+1, len);

    // read first word (cmd_out)
    sscanf(buf, " %31s", cmd_out);

    // Additional for send command
    if(strcmp(cmd_out, "send") == 0 && can_id_out && data_out && dlc_out){
        char dout[32] = {0};  // max 8 bytes --> 16 chars + margin
        unsigned long cid = 0;
        int n = sscanf(buf, " %*s %lX %d %31s", &cid, dlc_out, dout);
        if (n != 3) return false;
        *can_id_out = (uint32_t) cid;
        for(int i=0; i<(*dlc_out) && i<8; i++){
            char temp[3] = {dout[i*2], dout[i*2+1], 0};
            data_out[i] = (uint8_t)strtoul(temp, NULL, 16);
        }
    }
    return true;
}