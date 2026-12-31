#ifndef SBV_CONFIG_H
#define SBV_CONFIG_H

/* Select the STM32 family from the device define supplied by the project. */
#if defined(STM32F407xx) || defined(STM32F4xx)
#define STM32F4xx
#elif !defined(ESP32xx_IDF) && !defined(STM32F1xx)
#define STM32F1xx
#endif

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