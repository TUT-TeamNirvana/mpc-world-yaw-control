#include "pc_usb_link.h"

#include "main.h"
#include "bsp_log.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

volatile PcUsbDebug g_pc_usb_debug;

#if PC_LINK_ENABLE
#include "IMU.h"
#define PC_USB_RX_CAPACITY 512U
#define PC_USB_TX_PERIOD_MS 2U

static uint8_t rx_queue[PC_USB_RX_CAPACITY];
static uint32_t rx_time[PC_USB_RX_CAPACITY];
static volatile uint16_t write_pos, read_pos;
static volatile bool ready, reset_requested;
static SpVisionParser vision_parser;
static PcParser nav_parser;
static PcUsbSnapshot published;
static SpGimbalState state;
static bool state_ready;
static uint8_t tx[SP_VISION_TX_BYTES];
static uint32_t last_tx;
static uint32_t last_log;

/* 同口帧头解复用：一次只装配一种帧，避免半包交叉污染。 */
typedef enum {
    PC_USB_DEMUX_IDLE = 0,
    PC_USB_DEMUX_SP,
    PC_USB_DEMUX_NAV,
    PC_USB_DEMUX_TARGET
} PcUsbDemuxKind;
static PcUsbDemuxKind demux_kind;
static uint8_t demux_buf[PC_TARGET_BYTES];
static size_t demux_used;
static uint32_t demux_stamp_ms;

static void DemuxReset(void)
{
    demux_kind = PC_USB_DEMUX_IDLE;
    demux_used = 0U;
    demux_stamp_ms = 0U;
}

static void DemuxFeedByte(uint8_t byte, uint32_t received_ms)
{
    /* 长时间残片作废，避免与很久之后的新帧拼接。 */
    if (demux_used != 0U &&
        (uint32_t)(received_ms - demux_stamp_ms) >= PC_TARGET_TIMEOUT_MS) {
        DemuxReset();
    }
    if (demux_kind == PC_USB_DEMUX_IDLE) {
        if (byte == (uint8_t)'S') {
            demux_kind = PC_USB_DEMUX_SP;
            demux_buf[0] = byte;
            demux_used = 1U;
            demux_stamp_ms = received_ms;
        } else if (byte == 0xA6U) {
            demux_kind = PC_USB_DEMUX_NAV;
            demux_buf[0] = byte;
            demux_used = 1U;
            demux_stamp_ms = received_ms;
        } else if (byte == 0xA5U) {
            demux_kind = PC_USB_DEMUX_TARGET;
            demux_buf[0] = byte;
            demux_used = 1U;
            demux_stamp_ms = received_ms;
        }
        return;
    }

    if (demux_kind == PC_USB_DEMUX_SP && demux_used == 1U && byte != (uint8_t)'P') {
        /* 假 'S'：回退，让当前字节重新判定。 */
        DemuxReset();
        DemuxFeedByte(byte, received_ms);
        return;
    }

    if (demux_used >= sizeof(demux_buf)) {
        DemuxReset();
        DemuxFeedByte(byte, received_ms);
        return;
    }
    demux_buf[demux_used++] = byte;
    demux_stamp_ms = received_ms;

    size_t need = 0U;
    if (demux_kind == PC_USB_DEMUX_SP) need = SP_VISION_RX_BYTES;
    else if (demux_kind == PC_USB_DEMUX_NAV) need = PC_NAV_BYTES;
    else if (demux_kind == PC_USB_DEMUX_TARGET) need = PC_TARGET_BYTES;
    if (need == 0U || demux_used < need) return;

    if (demux_kind == PC_USB_DEMUX_SP) {
        SpVisionParserFeed(&vision_parser, demux_buf, need, received_ms);
    } else {
        PcParserFeed(&nav_parser, demux_buf, need, received_ms);
    }
    DemuxReset();
}

/* INS 已在 board_rotate 后对齐机械 FLU，上行直接发解算四元数。 */
static void CopyVisionGimbalQuaternion(float out[4], const float solver_q[4])
{
    memcpy(out, solver_q, 4U * sizeof(float));
}

void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{
    if (!ready || bytes == NULL || reset_requested) return;
    const unsigned free_bytes =
        (read_pos + PC_USB_RX_CAPACITY - write_pos - 1U) % PC_USB_RX_CAPACITY;
    if (len > free_bytes) {
        ++g_pc_usb_debug.rx_overflows;
        reset_requested = true;
        return;
    }
    const uint32_t now = HAL_GetTick();
    uint16_t write = write_pos;
    for (uint32_t i = 0; i < len; ++i) {
        rx_queue[write] = bytes[i];
        rx_time[write] = now;
        write = (write + 1U) % PC_USB_RX_CAPACITY;
    }
    __DMB();
    write_pos = write;
    g_pc_usb_debug.rx_bytes += len;
}

void PcUsbDisconnectISR(void) { reset_requested = true; }
void PcUsbRearmErrorISR(void) { ++g_pc_usb_debug.rx_rearm_errors; }
void PcUsbLineCodingISR(uint32_t baud) { g_pc_usb_debug.line_baud = baud; }

void PcUsbInit(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ready = false;
    write_pos = read_pos = 0U;
    reset_requested = false;
    SpVisionParserInit(&vision_parser);
    PcParserInit(&nav_parser);
    DemuxReset();
    memset(&published, 0, sizeof(published));
    memset((void *)&g_pc_usb_debug, 0, sizeof(g_pc_usb_debug));
    state_ready = false;
    last_tx = 0U;
    last_log = 0U;
    ready = true;
    __set_PRIMASK(mask);
}

/* 放行 mode=1（瞄准）、mode=2（瞄准并发弹）与 mode=3（全向搜寻）作为有效视觉指令。 */
static bool PcUsbCommandAccepted(uint8_t mode)
{
    return mode == SP_VISION_AIM || mode == SP_VISION_AIM_FIRE ||
           mode == SP_VISION_SEARCH;
}

void PcUsbRead(PcUsbSnapshot *out)
{
    if (out == NULL) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = published;
    if (reset_requested) memset(out, 0, sizeof(*out));
    __set_PRIMASK(mask);

    const uint32_t now = HAL_GetTick();
    /* 视觉与导航共享物理口，但超时彼此独立，避免一方断流抹掉另一方。 */
    if (!out->online ||
        (uint32_t)(now - out->command_received_ms) >= SP_VISION_TIMEOUT_MS) {
        out->online = false;
        out->command_valid = false;
        memset(&out->command, 0, sizeof(out->command));
    } else {
        out->command_valid = PcUsbCommandAccepted(out->command.mode);
    }
    if (!out->nav_valid ||
        (uint32_t)(now - out->nav_received_ms) >= PC_NAV_TIMEOUT_MS) {
        out->nav_valid = false;
        memset(&out->nav, 0, sizeof(out->nav));
    }
}

void PcUsbSetState(const SpGimbalState *new_state)
{
    uint8_t check[SP_VISION_TX_BYTES];
    if (!SpVisionEncodeState(new_state, check)) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state = *new_state;
    state_ready = true;
    __set_PRIMASK(mask);
}

void PcUsbTaskStep(void)
{
    if (!ready) return;
    if (reset_requested) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        read_pos = write_pos;
        SpVisionParserInit(&vision_parser);
        PcParserInit(&nav_parser);
        DemuxReset();
        memset(&published, 0, sizeof(published));
        state_ready = false;
        reset_requested = false;
        __set_PRIMASK(mask);
    }

    for (unsigned count = 0U;
         count < PC_USB_RX_CAPACITY && read_pos != write_pos; ++count) {
        const uint16_t read = read_pos;
        __DMB();
        const uint8_t byte = rx_queue[read];
        const uint32_t received = rx_time[read];
        __DMB();
        read_pos = (read + 1U) % PC_USB_RX_CAPACITY;
        DemuxFeedByte(byte, received);
    }

    const uint32_t now = HAL_GetTick();
    PcUsbSnapshot next = {0};
    next.online = SpVisionCommandRead(&vision_parser, now, &next.command);
    next.command_valid = next.online && PcUsbCommandAccepted(next.command.mode);
    next.command_received_ms = vision_parser.command_ms;
    next.command_count = vision_parser.command_count;
    next.nav_valid = PcNavigationRead(&nav_parser, now, &next.nav);
    next.nav_received_ms = nav_parser.nav_ms;
    next.nav_count = nav_parser.nav_count;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published = next;
    __set_PRIMASK(mask);

    g_pc_usb_debug.command_frames = vision_parser.command_count;
    g_pc_usb_debug.nav_frames = nav_parser.nav_count;
    g_pc_usb_debug.crc_errors = vision_parser.crc_errors + nav_parser.crc_errors;
    g_pc_usb_debug.invalid_frames =
        vision_parser.invalid_frames + nav_parser.invalid_frames;

    if ((uint32_t)(now - last_log) >= 1000U) {
        last_log = now;
        LOGINFO("[vision] online=%u mode=%u nav=%u rx=%lu frame=%lu navf=%lu crc=%lu invalid=%lu overflow=%lu rearm=%lu tx=%lu busy=%lu baud=%lu",
            (unsigned)next.online, (unsigned)next.command.mode,
            (unsigned)next.nav_valid,
            (unsigned long)g_pc_usb_debug.rx_bytes,
            (unsigned long)g_pc_usb_debug.command_frames,
            (unsigned long)g_pc_usb_debug.nav_frames,
            (unsigned long)g_pc_usb_debug.crc_errors,
            (unsigned long)g_pc_usb_debug.invalid_frames,
            (unsigned long)g_pc_usb_debug.rx_overflows,
            (unsigned long)g_pc_usb_debug.rx_rearm_errors,
            (unsigned long)g_pc_usb_debug.tx_started,
            (unsigned long)g_pc_usb_debug.tx_busy,
            (unsigned long)g_pc_usb_debug.line_baud);
    }

    if ((uint32_t)(now - last_tx) < PC_USB_TX_PERIOD_MS) return;
    last_tx = now;
    SpGimbalState snapshot;
    mask = __get_PRIMASK();
    __disable_irq();
    const bool have_state = state_ready;
    snapshot = state;
    __set_PRIMASK(mask);
    if (!have_state) return;
    /* Euler yaw/pitch/rates are published by the gimbal loop with real pitch/small
     * joints (PublishPcPose). Do NOT re-observe with joint=0 here — that breaks
     * TX after board remount and fights the joint-aware pose used for control.
     * Only refresh the quaternion to the mechanical FLU frame for MiniPC. */
    IMUAttitude_t attitude;
    if (IMU_ReadAttitude(&attitude)) {
        CopyVisionGimbalQuaternion(snapshot.q, attitude.q);
    } else {
        float solver_q[4];
        memcpy(solver_q, snapshot.q, sizeof(solver_q));
        CopyVisionGimbalQuaternion(snapshot.q, solver_q);
    }
    if (!SpVisionEncodeState(&snapshot, tx)) return;

    mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL) {
        ++g_pc_usb_debug.tx_not_ready;
    } else if (cdc->TxState != 0U) {
        ++g_pc_usb_debug.tx_busy;
    } else {
        const uint8_t result = CDC_Transmit_FS(tx, SP_VISION_TX_BYTES);
        if (result == USBD_OK) ++g_pc_usb_debug.tx_started;
        else if (result == USBD_BUSY) ++g_pc_usb_debug.tx_busy;
        else ++g_pc_usb_debug.tx_not_ready;
    }
    __set_PRIMASK(mask);
}

#else
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{ (void)bytes; (void)len; }
void PcUsbDisconnectISR(void) {}
void PcUsbRearmErrorISR(void) {}
void PcUsbLineCodingISR(uint32_t baud) { (void)baud; }
void PcUsbInit(void) {}
void PcUsbTaskStep(void) {}
void PcUsbRead(PcUsbSnapshot *out)
{ if (out != NULL) memset(out, 0, sizeof(*out)); }
void PcUsbSetState(const SpGimbalState *new_state) { (void)new_state; }
#endif