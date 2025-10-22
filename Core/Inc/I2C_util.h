/**
  ******************************************************************************
  * @file    i2c_utils.h
  * @brief   Generic I2C Read/Write Utility Functions for STM32F303
  ******************************************************************************
  */

#ifndef __I2C_UTILS_H
#define __I2C_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f3xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Default I2C timeout */
#define I2C_UTILS_TIMEOUT_MS    100

/* Status codes */
typedef enum {
    I2C_UTIL_OK = 0,
    I2C_UTIL_ERROR,
    I2C_UTIL_ERROR_TIMEOUT,
    I2C_UTIL_ERROR_PARAM
} I2C_Util_Status;

/* Function Prototypes */

/**
 * @brief Write a single byte to I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Data byte to write
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
 I2C_Util_Status I2C_WriteByte(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t data, uint32_t timeout);

/**
 * @brief Write 2 bytes (word) to I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: 16-bit data to write
 * @param msb_first: true for MSB first, false for LSB first
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
 I2C_Util_Status I2C_WriteWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint16_t data, bool msb_first, uint32_t timeout);

/**
 * @brief Write 4 bytes (dword) to I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: 32-bit data to write
 * @param msb_first: true for MSB first, false for LSB first
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_WriteDWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint32_t data, bool msb_first, uint32_t timeout);

/**
 * @brief Write multiple bytes to I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Pointer to data buffer
 * @param length: Number of bytes to write
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_WriteBytes(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t length, uint32_t timeout);

/**
 * @brief Read a single byte from I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Pointer to store read data
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_ReadByte(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint32_t timeout);

/**
 * @brief Read 2 bytes (word) from I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Pointer to store 16-bit data
 * @param msb_first: true for MSB first, false for LSB first
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_ReadWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint16_t *data, bool msb_first, uint32_t timeout);

/**
 * @brief Read 4 bytes (dword) from I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Pointer to store 32-bit data
 * @param msb_first: true for MSB first, false for LSB first
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_ReadDWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint32_t *data, bool msb_first, uint32_t timeout);

/**
 * @brief Read multiple bytes from I2C device
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param reg_addr: Register address
 * @param data: Pointer to buffer for read data
 * @param length: Number of bytes to read
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_ReadBytes(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t length, uint32_t timeout);

/**
 * @brief Check if I2C device is present
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval true if device responds, false otherwise
 */
bool I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint32_t timeout);

/**
 * @brief Scan I2C bus for connected devices
 * @param hi2c: I2C handle pointer
 * @param devices: Array to store found device addresses (at least 128 bytes)
 * @param max_devices: Maximum number of devices to find
 * @retval Number of devices found
 */
uint8_t I2C_ScanBus(I2C_HandleTypeDef *hi2c, uint8_t *devices, uint8_t max_devices);

/**
 * @brief Write without register address (direct write)
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param data: Pointer to data buffer
 * @param length: Number of bytes to write
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_WriteRaw(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t *data, uint16_t length, uint32_t timeout);

/**
 * @brief Read without register address (direct read)
 * @param hi2c: I2C handle pointer
 * @param dev_addr: 7-bit device address
 * @param data: Pointer to buffer for read data
 * @param length: Number of bytes to read
 * @param timeout: Timeout in milliseconds (0 = use default)
 * @retval I2C_Util_Status
 */
I2C_Util_Status I2C_ReadRaw(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t *data, uint16_t length, uint32_t timeout);


void Example_I2C_ScanBus(void);

#ifdef __cplusplus
}
#endif

#endif /* __I2C_UTILS_H */

