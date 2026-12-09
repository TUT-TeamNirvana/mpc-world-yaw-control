#ifndef PC_USB_LINK_H
#define PC_USB_LINK_H
#include "robot_param.h"
#include "pc_vision.h"
#include "sp_vision_protocol.h"

typedef struct {
    /* 视觉（SpVision 'S''P' 帧） */
    bool online;
    bool command_valid;
    SpVisionCommand command;
    uint32_t command_received_ms;
    uint32_t command_count;
    /* 导航（独立 0xA6 帧，与视觉字段分离） */
    bool nav_valid;
    PcNavigation nav;
    uint32_t nav_received_ms;
    uint32_t nav_count;
} PcUsbSnapshot;
typedef struct {
    uint32_t rx_bytes, rx_overflows, command_frames, nav_frames;
    uint32_t crc_errors, invalid_frames, tx_started, tx_busy, tx_not_ready;
    uint32_t rx_rearm_errors, line_baud;
} PcUsbDebug;
extern volatile PcUsbDebug g_pc_usb_debug;
/* CDC回调只入队；所有CRC和弹道计算均在USB任务中进行。 */
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len);
void PcUsbDisconnectISR(void);
void PcUsbRearmErrorISR(void);
void PcUsbLineCodingISR(uint32_t baud);
void PcUsbInit(void);
void PcUsbTaskStep(void);
/* 读取一致快照；视觉与导航各自按自身超时清零，互不抹掉对方。 */
void PcUsbRead(PcUsbSnapshot *out);
void PcUsbSetState(const SpGimbalState *state);
#endif