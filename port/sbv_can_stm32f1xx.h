#ifndef __SBV_CAN_STM32F1XX_H__
#define __SBV_CAN_STM32F1XX_H__

#include "sbv.h"
#include "sbv_rtos.h"

#ifdef STM32F1xx
#include "stm32f1xx_hal_can.h"

#define SBV_CAN_MAX_CHANNEL             (1)
#define SBV_CAN_RCV_BUFFER_SIZE         (64)

typedef CAN_HandleTypeDef       sbv_can_handle_t;
typedef CAN_TxHeaderTypeDef     sbv_can_tx_header_t;

typedef CAN_RxHeaderTypeDef     sbv_can_rx_header_t;

typedef struct sbv_can_tx_pkt_t {
    sbv_can_tx_header_t     sbv_can_header;
    uint8_t                 sbv_can_data[SBV_CAN_DATA_MAX_SIZE];
    uint32_t                sbv_can_mailbox;
} sbv_can_tx_pkt_t;

typedef struct sbv_can_rx_pkt_t {
    sbv_can_rx_header_t     sbv_can_header;
    uint8_t                 sbv_can_data[SBV_CAN_DATA_MAX_SIZE];
} sbv_can_rx_pkt_t;

typedef struct sbv_can_instance_t {
    uint8_t                 can_reg_callback;
    sbv_cqbuff*             can_rcv_buf;
    sbv_can_handle_t*       can_handle;
    sbv_rtos_task_handle_t  can_rx_notify_task;
}sbv_can_instance_t;

struct sbv_can_instances_list_t {
    sbv_can_instance_t* list[SBV_CAN_MAX_CHANNEL];
};

int
sbv_can_stm32f1xx_init(sbv_can_instance_t *can_instance,
                       void *can_handle);
void
sbv_can_stm32f1xx_deinit(sbv_can_instance_t *can_instance);
uint16_t
sbv_can_stm32f1xx_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                            uint8_t *data, uint16_t length);
uint16_t
sbv_can_stm32f1xx_rcv_data (sbv_can_instance_t *can_instance,
                            uint8_t *rcv_buffer, uint16_t buffer_length,
                            uint16_t rcv_timeout_ms);
int
sbv_can_stm32f1xx_std_id_get(const sbv_can_rx_header_t *can_header,
                             uint32_t *std_id);
int
sbv_can_stm32f1xx_data_length_get(const sbv_can_rx_header_t *can_header,
                                  uint8_t *data_length);
#endif /* STM32F1xx */
#endif /* __SBV_CAN_STM32F1XX_H__ */