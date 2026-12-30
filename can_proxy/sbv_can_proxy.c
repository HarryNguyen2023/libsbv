#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_proxy.h"

int
sbv_can_proxy_server_init(uint32_t stack_depth, uint32_t* stack_buffer,
                          uint32_t priority, void* can_handle) {
    
}