#ifndef SBV_PEER_H
#define SBV_PEER_H

typedef enum {
    SBV_PEER_UNKNOWN,
    SBV_PEER_MASTER_ESP32,
    SBV_PEER_SLAVE_STM32,
    SBV_PEER_MAX
} sbv_peer_id_t;

#endif /* SBV_PEER_H */