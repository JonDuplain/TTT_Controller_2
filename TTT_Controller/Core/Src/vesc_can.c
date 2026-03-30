#include "vesc_can.h"
#include <string.h>

/* Latest tachometer values from VESC STATUS_5, updated in the CAN RX ISR */
static volatile int32_t s_tach       = 0;
static volatile int32_t s_tach_abs   = 0;

static CAN_TxHeaderTypeDef s_tx_hdr;
static uint32_t             s_tx_mailbox;

/* Build the 29-bit extended CAN ID used by the VESC protocol */
static inline uint32_t vesc_eid(uint8_t pkt, uint8_t ctrl_id)
{
    return ((uint32_t)pkt << 8) | ctrl_id;
}

/* -------------------------------------------------------------------------
 * VESC_CAN_Init
 * ------------------------------------------------------------------------- */
void VESC_CAN_Init(CAN_HandleTypeDef *hcan)
{
    /* ---- RX filter: accept STATUS_5 frames from VESC_CTRL_ID only ----
     *
     * STM32 32-bit filter register layout (mask mode, extended frame):
     *   bits[31:3] = EXID[28:0]
     *   bit[2]     = IDE  (1 = extended)
     *   bit[1]     = RTR
     *   bit[0]     = 0
     */
    uint32_t target_eid = vesc_eid(VESC_PKT_STATUS_5, VESC_CTRL_ID);
    uint32_t filter_reg = (target_eid << 3) | 0x04u; /* set IDE bit */

    CAN_FilterTypeDef f = {0};
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = (uint16_t)(filter_reg >> 16);
    f.FilterIdLow          = (uint16_t)(filter_reg & 0xFFFFu);
    f.FilterMaskIdHigh     = 0xFFFFu; /* exact match on all 32 bits */
    f.FilterMaskIdLow      = 0xFFFFu;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;

    HAL_CAN_ConfigFilter(hcan, &f);
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_Start(hcan);
}

/* -------------------------------------------------------------------------
 * VESC_CAN_SetCurrent
 * ------------------------------------------------------------------------- */
void VESC_CAN_SetCurrent(CAN_HandleTypeDef *hcan, int32_t current_ma)
{
    if (current_ma >  MAX_CURRENT_MA) current_ma =  MAX_CURRENT_MA;
    if (current_ma < -MAX_CURRENT_MA) current_ma = -MAX_CURRENT_MA;

    /* VESC expects current in mA as a big-endian int32 */
    uint8_t data[4];
    data[0] = (uint8_t)((uint32_t)current_ma >> 24);
    data[1] = (uint8_t)((uint32_t)current_ma >> 16);
    data[2] = (uint8_t)((uint32_t)current_ma >>  8);
    data[3] = (uint8_t)((uint32_t)current_ma      );

    s_tx_hdr.ExtId              = vesc_eid(VESC_PKT_SET_CURRENT, VESC_CTRL_ID);
    s_tx_hdr.IDE                = CAN_ID_EXT;
    s_tx_hdr.RTR                = CAN_RTR_DATA;
    s_tx_hdr.DLC                = 4;
    s_tx_hdr.TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(hcan, &s_tx_hdr, data, &s_tx_mailbox);
}

/* -------------------------------------------------------------------------
 * VESC_CAN_SetCurrentBrake
 * ------------------------------------------------------------------------- */
void VESC_CAN_SetCurrentBrake(CAN_HandleTypeDef *hcan, int32_t brake_ma)
{
    if (brake_ma < 0) brake_ma = -brake_ma;
    if (brake_ma > MAX_CURRENT_MA) brake_ma = MAX_CURRENT_MA;

    uint8_t data[4];
    data[0] = (uint8_t)((uint32_t)brake_ma >> 24);
    data[1] = (uint8_t)((uint32_t)brake_ma >> 16);
    data[2] = (uint8_t)((uint32_t)brake_ma >>  8);
    data[3] = (uint8_t)((uint32_t)brake_ma      );

    s_tx_hdr.ExtId              = vesc_eid(VESC_PKT_SET_CURRENT_BRAKE, VESC_CTRL_ID);
    s_tx_hdr.IDE                = CAN_ID_EXT;
    s_tx_hdr.RTR                = CAN_RTR_DATA;
    s_tx_hdr.DLC                = 4;
    s_tx_hdr.TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(hcan, &s_tx_hdr, data, &s_tx_mailbox);
}

/* -------------------------------------------------------------------------
 * Accessors
 * ------------------------------------------------------------------------- */
int32_t VESC_CAN_GetTach(void)
{
    return s_tach;
}

float VESC_CAN_GetPositionDeg(void)
{
    return (float)s_tach * TACH_TO_DEG;
}

/* -------------------------------------------------------------------------
 * VESC_CAN_RxCallback  — call from HAL_CAN_RxFifo0MsgPendingCallback
 * ------------------------------------------------------------------------- */
void VESC_CAN_RxCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
            break;

        if (hdr.IDE != CAN_ID_EXT) continue;

        uint8_t pkt     = (uint8_t)((hdr.ExtId >> 8) & 0xFFu);
        uint8_t ctrl_id = (uint8_t)( hdr.ExtId        & 0xFFu);

        if (ctrl_id != VESC_CTRL_ID) continue;

        if (pkt == VESC_PKT_STATUS_5 && hdr.DLC == 8)
        {
            /* Big-endian int32 decode */
            s_tach = (int32_t)(
                ((uint32_t)data[0] << 24) |
                ((uint32_t)data[1] << 16) |
                ((uint32_t)data[2] <<  8) |
                 (uint32_t)data[3]);

            s_tach_abs = (int32_t)(
                ((uint32_t)data[4] << 24) |
                ((uint32_t)data[5] << 16) |
                ((uint32_t)data[6] <<  8) |
                 (uint32_t)data[7]);
        }
    }
}
