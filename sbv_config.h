#ifndef SBV_CONFIG_H
#define SBV_CONFIG_H

/* Define the HW platform use for the whole sbv library */
#define STM32F1xx
// #define ESP32xx_IDF

/* Define the IMU HW sensor type */
#define SBV_MPU9250

/* Define whether use built-in HW CRC module */
#undef SBV_HW_CRC

/*Define the data link layer for OTA*/
// #define SBV_OTA_CAN
#define SBV_OTA_UART

/* Define the software mode used for building
 * User model or Developer mode  
 */
#define SBV_DEVELOPER_MODE
// #undef SBV_DEVELOPER_MODE
// #define SBV_USER_MODE
#undef SBV_USER_MODE

#endif  /*SBV_CONFIG_H*/