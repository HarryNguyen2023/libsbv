#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_queue.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_ota_common.h"
#include "sbv_ota.h"
#include "sbv_ota_msg.h"
#include "sbv_ota_fsm_common.h"
#include "sbv_ota_master.h"
#include "sbv_ota_master_udp_status.h"

#define SBV_OTA_MASTER_QUEUE_DEPTH      (5)

#define SBV_OTA_MASTER_TX_MAX_RETRY     5

#define SBV_OTA_MASTER_RCV_DELAY_MS     (100)

#define SBV_OTA_MASTER_RCV_BUFFER_SIZE      (sizeof(sbv_ota_report_pkt_t))
#define SBV_OTA_MASTER_MSG_TIMEOUT_MS       50
#define SBV_OTA_MASTER_END_MSG_TIMEOUT_MS   (10 * 1000)

#define SBV_OTA_MASTER_NEXT_STATE(NS,T,ACK) \
    ((T) == SBV_OTA_MASTER_TX_MAX_RETRY) ? SBV_OTA_STATE_IDLE : \
        (((ACK)!=SBV_TRUE) ? SBV_OTA_STATE_IDLE : NS)

int sbv_ota_master_idle(sbv_ota_state_t current_state, void *data);
int sbv_ota_master_start(sbv_ota_state_t current_state, void *data);
int sbv_ota_master_header(sbv_ota_state_t current_state, void *data);
int sbv_ota_master_data(sbv_ota_state_t current_state, void *data);
int sbv_ota_master_end(sbv_ota_state_t current_state, void *data);

int sbv_ota_master_handle_queue_msg(sbv_queue_gen_msg_t *msg);
int sbv_ota_master_handle_fsm_msg(uint8_t *payload, uint16_t payload_len);
void sbv_ota_master_handle_state(void *data);
void sbv_ota_master_main_loop(void* param);
int sbv_ota_master_handle_resp(uint8_t* payload, uint16_t payload_len);
int sbv_ota_master_handle_report(uint8_t* payload, uint16_t payload_len);

sbv_rtos_static_task_t sbv_ota_master_handle_buff;

sbv_ota_master_t sbv_ota_master = {0};

sbv_ota_device_fw_status_t sbv_device_fw_udp_status[SBV_DEVICE_MAX] = {0};

struct sbv_ota_fsm_cb_t sbv_ota_master_state[SBV_OTA_STATE_MAX][SBV_OTA_STATE_MAX] = {
    {{SBV_OTA_STATE_IDLE,   sbv_ota_master_idle},
     {SBV_OTA_STATE_START,  sbv_ota_master_start},
     {SBV_OTA_STATE_HEADER, sbv_ota_master_idle},
     {SBV_OTA_STATE_DATA,   sbv_ota_master_idle},
     {SBV_OTA_STATE_END,    sbv_ota_master_idle}},
    
    {{SBV_OTA_STATE_IDLE,   sbv_ota_master_idle},
     {SBV_OTA_STATE_START,  sbv_ota_master_idle},
     {SBV_OTA_STATE_HEADER, sbv_ota_master_header},
     {SBV_OTA_STATE_DATA,   sbv_ota_master_idle},
     {SBV_OTA_STATE_END,    sbv_ota_master_idle}},

    {{SBV_OTA_STATE_IDLE,   sbv_ota_master_idle},
     {SBV_OTA_STATE_START,  sbv_ota_master_idle},
     {SBV_OTA_STATE_HEADER, sbv_ota_master_idle},
     {SBV_OTA_STATE_DATA,   sbv_ota_master_data},
     {SBV_OTA_STATE_END,    sbv_ota_master_idle}},

    {{SBV_OTA_STATE_IDLE,   sbv_ota_master_idle},
     {SBV_OTA_STATE_START,  sbv_ota_master_idle},
     {SBV_OTA_STATE_HEADER, sbv_ota_master_idle},
     {SBV_OTA_STATE_DATA,   sbv_ota_master_idle},
     {SBV_OTA_STATE_END,    sbv_ota_master_end}},

    {{SBV_OTA_STATE_IDLE,   sbv_ota_master_idle},
     {SBV_OTA_STATE_START,  sbv_ota_master_idle},
     {SBV_OTA_STATE_HEADER, sbv_ota_master_idle},
     {SBV_OTA_STATE_DATA,   sbv_ota_master_idle},
     {SBV_OTA_STATE_END,    sbv_ota_master_idle}},
};

inline uint8_t
sbv_ota_master_is_updating(void) {
    return sbv_ota_master.is_updating;
}

inline void
sbv_ota_master_set_is_updating(uint8_t is_updating) {
    sbv_ota_master.is_updating = is_updating;
}

inline uint8_t
sbv_ota_master_get_updating_slave_number(void) {
    return sbv_ota_master.updating_slave_number;
}

inline void
sbv_ota_master_increase_updating_slave_number(void) {
    sbv_ota_master.updating_slave_number++;
}

inline void
sbv_ota_master_decrease_updating_slave_number(void) {
    if (sbv_ota_master.updating_slave_number) {
        sbv_ota_master.updating_slave_number--;
    }
}

inline uint8_t
sbv_ota_master_is_send_all_data(void) {
    return sbv_ota_master.send_all_data;
}

inline sbv_ota_state_t
sbv_ota_master_get_current_state(void) {
    return sbv_ota_master.state;
}

inline sbv_ota_state_t
sbv_ota_master_get_next_state(void) {
    return sbv_ota_master.next_state;
}

void
sbv_ota_master_deinit(void) {
    if (sbv_ota_master.task.rx_queue) {
        sbv_queue_task_queue_delete(SBV_TASK_OTA_MASTER);
        sbv_ota_master.task.rx_queue = NULL;
    }

    sbv_ota_master_fsm_reset();

    sbv_ota_master.task.id = SBV_TASK_UNKNOWN;
}

void
sbv_ota_master_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority) {
    int ret;

    // Avoid re-init task that finished initialized
    if (SBV_TASK_OTA_MASTER == sbv_ota_master.task.id)
        return SBV_ERROR;

    sbv_ota_master.task.id     = SBV_TASK_OTA_MASTER;
    sbv_ota_master.task.name   = sbv_task_get_name_from_id(SBV_TASK_OTA_MASTER);

    sbv_ota_master.task.stack_depth = stack_depth;
    sbv_ota_master.task.priority    = priority;

    // Set default log level
    sbv_log_set_task_log_level(SBV_TASK_OTA_MASTER, LOG_LEVEL_INFO);

    // Initiate the rx queue
    ret = sbv_queue_task_queue_create(SBV_TASK_OTA_MASTER,
                                      SBV_OTA_MASTER_QUEUE_DEPTH,
                                      sizeof(sbv_queue_gen_msg_t *),
                                      SBV_QUEUE_ITEM_GEN_MSG);
    if (ret != SBV_OK) {
        goto DE_INIT;
    }

    sbv_ota_master.task.rx_queue = sbv_get_task_queue(SBV_TASK_OTA_MASTER);

    // Init the random seed for the OTA crypto system
    sbv_ota_random_init_unique();

    sbv_ota_master_fsm_reset();

    sbv_ota_master.task.handle = sbv_rtos_task_create_static(sbv_ota_master_main_loop, sbv_ota_master.task.name,
                                                             stack_depth, NULL, priority, stack_buffer,
                                                             &sbv_ota_master_handle_buff);
    if (sbv_ota_master.task.handle == NULL) {
        LOG_ERROR("Failed create OTA master task");
        goto DE_INIT;
    }

    return SBV_OK;

DE_INIT:
    sbv_ota_master_deinit();
    return SBV_ERROR;
}

void
sbv_ota_master_fsm_reset(void) {
    sbv_ota_master.state            = SBV_OTA_STATE_IDLE;
    sbv_ota_master.next_state       = SBV_OTA_STATE_IDLE;
    sbv_ota_master.is_updating      = SBV_FALSE;
    sbv_ota_master.send_all_data    = SBV_FALSE;

    sbv_ota_master.seq_num          = 0;

    sbv_ota_master.updating_slave_number = 0;

    sbv_ota_master.ota_master_fsm_cb_func = NULL;

    LOG_INFO("Resetting the OTA master FSM");
}

void
sbv_ota_master_main_loop(void* param) {
    (void)param;
    int ret;
    sbv_queue_gen_msg_t *queue_msg;

    LOG_INFO("OTA Master task starting up...");

    // TODO: Load fw status upd from filesystem

    for (;;) {
        ret = sbv_queue_rcv_msg(SBV_TASK_OTA_MASTER, &queue_msg,
                                SBV_OTA_MASTER_RCV_DELAY_MS);
        if (ret == SBV_OK) {
            sbv_ota_master_handle_queue_msg(queue_msg);
            sbv_queue_gen_msg_free(queue_msg);
        }
    }
}

int
sbv_ota_master_handle_get_udp_status_msg(sbv_task_id_t client) {
    int ret;
    sbv_queue_gen_msg_t *msg;
    sbv_ota_master_get_udp_status_msg_t upd_status_msg;

    if (! sbv_task_is_valid_task_id(client) || client == SBV_TASK_OTA_MASTER) {
        return SBV_ERROR;
    }

    upd_status_msg.is_updating = sbv_ota_master_is_updating();

    msg = sbv_queue_gen_msg_alloc(SBV_TASK_OTA_MASTER,
                                  SBV_MSG_OTA_MASTER_GET_UPD_STATUS_RESP,
                                  (uint16_t)sizeof(upd_status_msg));
    if (! msg) {
        LOG_ERROR("Failed allocate OTA master udp state response");
        return SBV_ERROR;
    }

    memcpy(msg->payload, &upd_status_msg, sizeof(upd_status_msg));

    ret = sbv_queue_send_msg_to_task(client, msg, SBV_OTA_MASTER_MSG_TIMEOUT_MS);
    if (ret != SBV_OK) {
        sbv_queue_gen_msg_free(msg);
        LOG_ERROR("Failed send OTA master udp state msg");
        return ret;
    }

    LOG_INFO("Handle OTA master udp state msg from task=%d", client);
    return SBV_OK;
}

int
sbv_ota_master_handle_new_fw_img_msg(sbv_task_id_t client,
                                     sbv_ota_master_new_fw_img_req_msg_t *req_msg) {
    int ret;
    sbv_queue_gen_msg_t *msg;
    sbv_ota_master_new_fw_img_resp_msg_t resp_msg;

    if (! req_msg) {
        return SBV_ERROR;
    }

    if (! sbv_task_is_valid_task_id(client) || client != SBV_TASK_OTA_FW_DOWNLOAD) {
        return SBV_ERROR;
    }

    if (sbv_ota_master_is_updating()) {
        resp_msg.response = SBV_OTA_MASTER_NEW_FW_IMG_RESP_ERROR_UPDATING;
        goto RESP;
    }

    // TODO: Check if filepath exist in fs and fast open it
    if (req_msg->fw_file_path_length == 0) {
        resp_msg.response = SBV_OTA_MASTER_NEW_FW_IMG_RESP_ERROR_FILE_NOT_EXIST;
        goto RESP;
    }

    resp_msg.response = SBV_OTA_MASTER_NEW_FW_IMG_RESP_OK;

RESP:
    msg = sbv_queue_gen_msg_alloc(SBV_TASK_OTA_MASTER,
                                  SBV_MSG_OTA_MASTER_NEW_FW_IMG_RESP,
                                  (uint16_t)sizeof(resp_msg));
    if (! msg) {
        LOG_ERROR("Failed allocate OTA master new fw img response");
        return SBV_ERROR;
    }

    memcpy(msg->payload, &resp_msg, sizeof(resp_msg));

    ret = sbv_queue_send_msg_to_task(client, msg, SBV_OTA_MASTER_MSG_TIMEOUT_MS);
    if (ret != SBV_OK) {
        sbv_queue_gen_msg_free(msg);
        LOG_ERROR("Failed send OTA master new fw img resp msg");
        return ret;
    }

    LOG_INFO("Handle OTA master new fw img msg from task=%d", client);

    // Start invoke the FSM of the OTA protocol
    if (SBV_OTA_MASTER_NEW_FW_IMG_RESP_OK == resp_msg.response) {
        sbv_ota_master_set_is_updating(SBV_TRUE);

        sbv_ota_master.next_state = SBV_OTA_STATE_START;
        sbv_ota_master_handle_state(NULL);
    }

    return SBV_OK;
}

int
sbv_ota_master_handle_restramission(sbv_device_model_t device) {
    int ret;
    sbv_ota_state_t current_state;

    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    current_state = sbv_ota_master_get_current_state();

    switch (current_state)
    {
    case SBV_OTA_STATE_START:
        ret = sbv_ota_msg_send_cmd(device, SBV_OTA_CMD_START, sbv_ota_master.seq_num,
                                   SBV_OTA_MASTER_MSG_TIMEOUT_MS);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed resend OTA cmd START msg to device=%d", device);
            return ret;
        }
        break;

    case SBV_OTA_STATE_HEADER:
        break;
    case SBV_OTA_STATE_DATA:
        break;
    case SBV_OTA_STATE_END:
         ret = sbv_ota_msg_send_cmd(device, SBV_OTA_CMD_END, sbv_ota_master.seq_num,
                                    SBV_OTA_MASTER_MSG_TIMEOUT_MS);
        if (ret != SBV_OK) {
            LOG_ERROR ("Failed resend OTA cmd End msg to device=%d", device);
            return ret;
        }
        break;

    default:
        LOG_ERROR("Invalid OTA master state for retransmission, state=%d", current_state);
        break;
    }

    return SBV_OK;
}

int
sbv_ota_master_handle_ota_resp_timeout_msg(sbv_ota_master_ota_resp_timeout_msg_t *msg) {
    int ret;
    sbv_device_model_t device;
    uint8_t timeout_time;
    sbv_ota_state_t current_state;

    if (! msg) {
        return SBV_ERROR;
    }

    device = (sbv_device_model_t)msg->device;
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    ret = sbv_ota_master_get_device_timeout_time(device, &timeout_time);
    if (ret != SBV_OK) {
        return SBV_ERROR;
    }

    current_state = sbv_ota_master_get_current_state();

    if (++timeout_time >= SBV_OTA_MASTER_TIMER_TIMEOUT_TIME_MAX) {
        // Reset the table of updating status of device
        sbv_ota_master_device_udp_status_reset(device);

        // Decrease number of updating slave
        sbv_ota_master_decrease_updating_slave_number();

        // If no more slave is active, then abort the updating process
        if (sbv_ota_master_get_updating_slave_number() == 0) {
            sbv_ota_master_fsm_reset();
        } else if (sbv_ota_master_get_device_in_state(current_state) == sbv_ota_master_get_updating_slave_number()) {
            // If the last waiting slave was inactive, move on to the next state with the rest
            // Move on to the new state if receive responses from all slave devices
            sbv_ota_master.next_state = sbv_ota_fsm_next_desired_state(current_state);
            sbv_ota_master_handle_state(NULL);
        }
    } else {
        // Retransmission of the message on the current state to OTA slave device
        sbv_ota_master_handle_restramission(device);

        // Reset the OTA timeout timer
        sbv_ota_master_reset_ota_timeout_timer(device);

        // Update the device timeout time
        sbv_ota_master_set_device_timeout_time(device, timeout_time);
    }

    return SBV_OK;
}

int
sbv_ota_master_handle_queue_msg(sbv_queue_gen_msg_t *msg) {
    if (! msg || msg->h.length != 0) {
        return SBV_ERROR;
    }

    if (sbv_task_is_valid_task_id(msg->h.client)
        || msg->h.client == SBV_TASK_OTA_MASTER) {
        return SBV_ERROR;
    }

    switch (msg->h.type) {
    case SBV_MSG_OTA_MASTER_GET_UPD_STATUS_REQ:
        return sbv_ota_master_handle_get_udp_status_msg(msg->h.client);

    case SBV_MSG_OTA_MASTER_NEW_FW_IMG_REQ:
        return sbv_ota_master_handle_new_fw_img_msg(msg->h.client, msg->payload);

    case SBV_MSG_OTA_MASTER_FSM_RESP:
        if (sbv_ota_master.ota_master_fsm_cb_func) {
            return (sbv_ota_master.ota_master_fsm_cb_func) (msg->payload, msg->h.length);
        }
        return SBV_OK;
    
    case SBV_NSG_OTA_MASTER_RESP_TIMEOUT:
        return sbv_ota_master_handle_ota_resp_timeout_msg(msg->payload);

    default:
        LOG_WARN ("Invalid Master OTA msg type=%d", msg->h.type);
        return SBV_ERROR;
    }
}

void
sbv_ota_master_set_fsm_cb_func(int (*cb_func)(void *)) {
    sbv_ota_master.ota_master_fsm_cb_func   = cb_func;
}

void sbv_ota_master_handle_state(void *data) {
    sbv_ota_state_t current_state, next_state;

    current_state = sbv_ota_master_get_current_state();
    next_state    = sbv_ota_master_get_next_state();

    LOG_INFO ("OTA master FSM change state %s to %s",
              sbv_ota_fsm_state_to_string(current_state),
              sbv_ota_fsm_state_to_string(next_state));

    if (next_state == SBV_OTA_STATE_IDLE) {
        sbv_ota_master_reset ();
        return;
    }

    sbv_ota_fsm_handle_state(sbv_ota_master_state,
                             current_state, next_state, data);
    sbv_ota_master.state = next_state;
}

int
sbv_ota_master_idle (sbv_ota_state_t current_state, void *data) {
    /* Do nothing */
    (void)current_state;
    (void)data;
    return SBV_OK;
}

int
sbv_ota_master_start(sbv_ota_state_t current_state, void *data) {
    (void)data;
    int ret, i;
    uint8_t retry_time, is_updating;

    if (current_state != SBV_OTA_STATE_IDLE) {
        sbv_ota_master.next_state = SBV_OTA_STATE_IDLE;
        LOG_ERROR("Invalid state=%d, expected=%d", current_state, SBV_OTA_STATE_IDLE);
        return SBV_ERROR;
    }

    // For every new start of the OTA update session,
    // we need to randomly generate a new seq number
    sbv_ota_master.seq_num = sbv_ota_get_random_seq_number();
    LOG_INFO("OTA master intial seq num=%d", sbv_ota_master.seq_num);

    // Start sending cmd START msg to slave devices first and
    // then to OTA slave task on the same master device
    for (i = SBV_DEVICE_UNKNOWN + 1; i < SBV_DEVICE_MAX; ++i) {
        retry_time = 0;
        do {
            ret = sbv_ota_msg_send_cmd(i, SBV_OTA_CMD_START, sbv_ota_master.seq_num,
                                       SBV_OTA_MASTER_MSG_TIMEOUT_MS);
            if (ret != SBV_OK) {
                LOG_ERROR ("Failed send OTA cmd Start to device=%d, retry num=%u", i, retry_time);
                retry_time++;
                continue;
            }
            break;
        } while (retry_time < SBV_OTA_MASTER_TX_MAX_RETRY);

        // Start OTA timeout timer to monitor for slave device resp
        is_updating = (SBV_OK == ret);
        ret = sbv_ota_master_create_ota_timeout_timer(i);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed create OTA timeout timer for device=%d", i);
            continue;
        } else {
            // Set device updating status
            ret = sbv_ota_master_set_device_updating(i, is_updating);
            if (ret != SBV_OK) {
                LOG_ERROR("Failed set start updating for device=%d", i);
            } else {
                LOG_INFO("Start updating process for device=%d", i);
            }

            // Set device initial seq number
            ret = sbv_ota_master_set_device_peer_seq_num(i, sbv_ota_master.seq_num);
            if (ret != SBV_OK) {
                LOG_ERROR("Failed set seq num for device=%d", i);
            } else {
                LOG_INFO("Set initial seq num=%d for device=%d", sbv_ota_master.seq_num, i);
            }

            // Increment of the updating number of slave
            sbv_ota_master_increase_updating_slave_number();
        }
    }

    // Set the invoke cb FSM msg handling function
    sbv_ota_master_set_fsm_cb_func(sbv_ota_master_handle_fsm_msg);

    return SBV_OK;
}

int sbv_ota_master_header (sbv_ota_state_t current_state, void *data) {
    (void)data;
    int ret, i;
    uint8_t retry_time, *images;
    sbv_ota_fw_metadata_t data_info;

    if (current_state != SBV_OTA_STATE_START) {
        sbv_ota_master.next_state = SBV_OTA_STATE_IDLE;
        LOG_ERROR("Invalid state=%d, expected=%d", current_state, SBV_OTA_STATE_START);
        return SBV_ERROR;
    }

    // TODO: Read the images metadata from the filesystem

    // Increase the expected seq number by the size of the next packet
    sbv_ota_master.seq_num += SBV_OTA_HEADER_PACKET_LEN;

    for (i = SBV_DEVICE_UNKNOWN + 1; i < SBV_DEVICE_MAX; ++i) {
        retry_time = 0;
        do {
            ret = sbv_ota_msg_send_data_header(images, &data_info, sbv_ota_master.seq_num,
                                               SBV_OTA_MASTER_MSG_TIMEOUT_MS);
            if (ret != SBV_OK) {
                LOG_ERROR ("Failed send OTA Header msg to device=%d, retry num=%u", i, retry_time);
                retry_time++;
                continue;
            }
            break;
        } while (retry_time < SBV_OTA_MASTER_TX_MAX_RETRY);

        // Reset the OTA timeout timer again
        sbv_ota_master_reset_ota_timeout_timer(i);
    }

    // Set the invoke cb FSM msg handling function
    sbv_ota_master_set_fsm_cb_func(sbv_ota_master_handle_fsm_msg);

    return SBV_OK;
}

int sbv_ota_master_data (sbv_ota_state_t current_state, void *data) {
    (void)data;
    int ret, i;
    uint8_t retry_time, *images;
    uint16_t image_length, chunk_length;

    if (current_state != SBV_OTA_STATE_HEADER) {
        sbv_ota_master.next_state = SBV_OTA_STATE_IDLE;
        LOG_ERROR("Invalid state=%d, expected=%d", current_state, SBV_OTA_STATE_HEADER);
        return SBV_ERROR;
    }

    chunk_length = (image_length > SBV_OTA_DATA_MAX_SIZE) ? SBV_OTA_DATA_MAX_SIZE : image_length;
    image_length = (image_length > SBV_OTA_DATA_MAX_SIZE) ? (image_length - SBV_OTA_DATA_MAX_SIZE) : 0;

    // Read the fw images in rage from the filesystem

    // Increase the expected seq number by the size of the next packet
    sbv_ota_master.seq_num += chunk_length;

    for (i = SBV_DEVICE_UNKNOWN + 1; i < SBV_DEVICE_MAX; ++i) {
        retry_time = 0;
        do {
            ret = sbv_ota_msg_send_data_frame(images, chunk_length, sbv_ota_master.seq_num,
                                              SBV_OTA_MASTER_MSG_TIMEOUT_MS);
            if (ret != SBV_OK) {
                LOG_ERROR ("Failed send OTA DATA msg to device=%d, retry num=%u", i, retry_time);
                retry_time++;
                continue;
            }
            break;
        } while (retry_time < SBV_OTA_MASTER_TX_MAX_RETRY);

        // Reset the OTA timeout timer again
        sbv_ota_master_reset_ota_timeout_timer(i);
    }

    // Set the invoke cb FSM msg handling function
    sbv_ota_master_set_fsm_cb_func(sbv_ota_master_handle_fsm_msg);
    
    return SBV_OK;
}

int sbv_ota_master_end (sbv_ota_state_t current_state, void *data) {
    (void)data;
    int ret, i;
    uint8_t retry_time;

    if (current_state != SBV_OTA_STATE_DATA) {
        sbv_ota_master.next_state = SBV_OTA_STATE_IDLE;
        LOG_ERROR("Invalid state=%d, expected=%d", current_state, SBV_OTA_STATE_DATA);
        return SBV_ERROR;
    }

    // Increase the expected seq number by the size of the next packet
    sbv_ota_master.seq_num += SBV_OTA_CMD_PACKET_LEN;

    for (i = SBV_DEVICE_UNKNOWN + 1; i < SBV_DEVICE_MAX; ++i) {
        retry_time = 0;
        do {
            ret = sbv_ota_msg_send_cmd(i, SBV_OTA_CMD_END, sbv_ota_master.seq_num,
                                        SBV_OTA_MASTER_MSG_TIMEOUT_MS);
            if (ret != SBV_OK) {
                LOG_ERROR ("Failed send OTA cmd End msg to device=%d, retry num=%u", i, retry_time);
                retry_time++;
                continue;
            }
            break;
        } while (retry_time < SBV_OTA_MASTER_TX_MAX_RETRY);

        // Reset the OTA timeout timer again
        sbv_ota_master_reset_ota_timeout_timer(i);
    }

    // Set the invoke cb FSM msg handling function
    sbv_ota_master_set_fsm_cb_func(sbv_ota_master_handle_fsm_msg);

    return ret;
}

int
sbv_ota_master_handle_resp(uint8_t* payload, uint16_t payload_len) {
    int ret;
    uint16_t peer_seq_num;
    sbv_ota_resp_pkt_t *resp_pkt;
    sbv_ota_pkt_common_header_t *header;

    header = (sbv_ota_pkt_common_header_t *)payload;
    if (! header || payload_len != sizeof(sbv_ota_resp_pkt_t)) {
        return SBV_ERROR;
    }

    ret = sbv_ota_packet_header_validate(header, SBV_OTA_PACKET_TYPE_RESPONSE);
    if (ret != SBV_OK) {
        LOG_ERROR ("Invalid header of reposne msg from OTA slave on device=%d", header->src_device);
        return ret;
    }

    ret = sbv_ota_master_get_device_peer_seq_num(header->src_device, &peer_seq_num);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to get seq num of device=%d", header->src_device);
        return SBV_ERROR;
    }

    resp_pkt = (sbv_ota_resp_pkt_t *)payload;
    ret = sbv_ota_msg_rx_resp_packet_validate(resp_pkt, peer_seq_num);
    if (ret != SBV_OK) {
        LOG_ERROR ("Invalid reposne packet from OTA slave on device=%d", header->src_device);
        return ret;
    }

    // Update device peer sequence number
    sbv_ota_master_set_device_peer_seq_num(header->src_device, peer_seq_num);

    LOG_INFO("Received OTA resp msg from OTA slave on device=%d", header->src_device);

    return SBV_OK;
}

int
sbv_ota_master_handle_report(uint8_t* payload, uint16_t payload_len) {
    int ret;
    uint16_t peer_seq_num;
    sbv_ota_report_pkt_t* report_pkt;
    sbv_ota_pkt_common_header_t *header;

    header = (sbv_ota_pkt_common_header_t *)payload;
    if (! header || payload_len != sizeof(sbv_ota_report_pkt_t)) {
        return SBV_ERROR;
    }

    ret = sbv_ota_packet_header_validate(header, SBV_OTA_PACKET_TYPE_REPORT);
    if (ret != SBV_OK) {
        LOG_ERROR ("Invalid header of report msg from OTA slave on device=%d", header->src_device);
        return ret;
    }

    ret = sbv_ota_master_get_device_peer_seq_num(header->src_device, &peer_seq_num);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to get seq num of device=%d", header->src_device);
        return SBV_ERROR;
    }

    report_pkt = (sbv_ota_report_pkt_t *)payload;
    ret = sbv_ota_msg_rx_report_packet_validate(report_pkt, peer_seq_num);
    if (ret != SBV_OK) {
        LOG_ERROR ("Invalid report packet from OTA slave on device=%d", header->src_device);
        return ret;
    }

    // Update device peer sequence number
    sbv_ota_master_set_device_peer_seq_num(header->src_device, peer_seq_num);

    LOG_INFO("Received OTA report msg from OTA slave on device=%d, update status=%s",
            header->src_device, sbv_ota_Update_status_to_string(report_pkt->status));

    // TODO: Save the report of the peer to filesystem

    return SBV_OK;
}

int
sbv_ota_master_handle_fsm_msg(uint8_t* payload, uint16_t payload_len) {
    int ret;
    sbv_device_model_t src_device;
    sbv_ota_state_t current_state;
    sbv_ota_pkt_common_header_t *header;
    sbv_rtos_tick_type_t now;

    if (! sbv_ota_master_is_updating()) {
        return SBV_ERROR;
    }

    header = (sbv_ota_pkt_common_header_t *)payload;
    if (! header) {
        return SBV_ERROR;
    }

    ret = SBV_OK;
    current_state = sbv_ota_master_get_current_state();

    switch (current_state) {
    case SBV_OTA_STATE_START:
    case SBV_OTA_STATE_HEADER:
    case SBV_OTA_STATE_DATA:
        ret = sbv_ota_master_handle_resp(payload, payload_len);
        break;

    case SBV_OTA_STATE_END:
        ret = sbv_ota_master_handle_report(payload, payload_len);
        break;

    default:
        LOG_ERROR("Invalid OTA master FSM state=%d", current_state);
        return SBV_ERROR;
    }

    if (ret != SBV_OK) {
        LOG_ERROR("Failed handling OTA master FSM msg at state=%s", sbv_ota_fsm_state_to_string(current_state));
        return ret;
    }

    // Stop the OTA timeout timer of the device
    src_device = header->src_device;
    sbv_ota_master_stop_ota_timeout_timer(src_device);

    now = sbv_rtos_get_tick();
    sbv_ota_master_set_device_last_resp_tick(src_device, now);

    // Reset device timeout time
    sbv_ota_master_set_device_timeout_time(src_device, 0);

    // Set current state of device
    if (SBV_OTA_STATE_DATA != current_state) {
        sbv_ota_master_set_device_state(src_device, current_state);
    } else if (sbv_ota_master_is_send_all_data()) {
        sbv_ota_master_set_device_state(src_device, current_state);
    } else {
        // Continue send all left DATA chunks
        sbv_ota_master_handle_state(NULL);
    }

    // Move on to the new state if receive responses from all slave devices
    if (sbv_ota_master_get_device_in_state(current_state)
            == sbv_ota_master_get_updating_slave_number()) {
        sbv_ota_master.next_state = sbv_ota_fsm_next_desired_state(current_state);
        sbv_ota_master_handle_state(NULL);
    }

    return SBV_OK;
}