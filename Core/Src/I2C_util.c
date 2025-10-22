/**
  ******************************************************************************
  * @file    i2c_utils.c
  ******************************************************************************
  */

#include <stdio.h>
#include "main.h"
#include "I2C_util.h"

/**
 * @brief Write a single byte to I2C device
 */
I2C_Util_Status I2C_WriteByte(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t data, uint32_t timeout)
{
    if (hi2c == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    uint8_t buffer[2];
    buffer[0] = reg_addr;
    buffer[1] = data;
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, buffer, 2, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Write 2 bytes (word) to I2C device
 */
I2C_Util_Status I2C_WriteWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint16_t data, bool msb_first, uint32_t timeout)
{
    if (hi2c == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    uint8_t buffer[3];
    buffer[0] = reg_addr;
    
    if (msb_first) {
        buffer[1] = (uint8_t)((data >> 8) & 0xFF);  // MSB
        buffer[2] = (uint8_t)(data & 0xFF);         // LSB
    } else {
        buffer[1] = (uint8_t)(data & 0xFF);         // LSB
        buffer[2] = (uint8_t)((data >> 8) & 0xFF);  // MSB
    }
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, buffer, 3, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Write 4 bytes (dword) to I2C device
 */
I2C_Util_Status I2C_WriteDWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint32_t data, bool msb_first, uint32_t timeout)
{
    if (hi2c == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    uint8_t buffer[5];
    buffer[0] = reg_addr;
    
    if (msb_first) {
        buffer[1] = (uint8_t)((data >> 24) & 0xFF);
        buffer[2] = (uint8_t)((data >> 16) & 0xFF);
        buffer[3] = (uint8_t)((data >> 8) & 0xFF);
        buffer[4] = (uint8_t)(data & 0xFF);
    } else {
        buffer[1] = (uint8_t)(data & 0xFF);
        buffer[2] = (uint8_t)((data >> 8) & 0xFF);
        buffer[3] = (uint8_t)((data >> 16) & 0xFF);
        buffer[4] = (uint8_t)((data >> 24) & 0xFF);
    }
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, buffer, 5, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Write multiple bytes to I2C device
 */
I2C_Util_Status I2C_WriteBytes(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t length, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL || length == 0) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    // 최대 버퍼 크기 체크 (레지스터 주소 1바이트 + 데이터)
    if (length > 255) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    uint8_t buffer[256];
    buffer[0] = reg_addr;
    
    for (uint16_t i = 0; i < length; i++) {
        buffer[i + 1] = data[i];
    }
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, buffer, length + 1, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Read a single byte from I2C device
 */
I2C_Util_Status I2C_ReadByte(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status;
    
    // Write register address
    status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, &reg_addr, 1, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    // Read data
    status = HAL_I2C_Master_Receive(hi2c, dev_addr << 1, data, 1, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Read 2 bytes (word) from I2C device
 */
I2C_Util_Status I2C_ReadWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint16_t *data, bool msb_first, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status;
    uint8_t buffer[2];
    
    // Write register address
    status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, &reg_addr, 1, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    // Read data
    status = HAL_I2C_Master_Receive(hi2c, dev_addr << 1, buffer, 2, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    if (msb_first) {
        *data = ((uint16_t)buffer[0] << 8) | buffer[1];
    } else {
        *data = buffer[0] | ((uint16_t)buffer[1] << 8);
    }
    
    return I2C_UTIL_OK;
}

/**
 * @brief Read 4 bytes (dword) from I2C device
 */
I2C_Util_Status I2C_ReadDWord(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint32_t *data, bool msb_first, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status;
    uint8_t buffer[4];
    
    // Write register address
    status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, &reg_addr, 1, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    // Read data
    status = HAL_I2C_Master_Receive(hi2c, dev_addr << 1, buffer, 4, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    if (msb_first) {
        *data = ((uint32_t)buffer[0] << 24) | 
                ((uint32_t)buffer[1] << 16) |
                ((uint32_t)buffer[2] << 8) | 
                buffer[3];
    } else {
        *data = buffer[0] | 
                ((uint32_t)buffer[1] << 8) |
                ((uint32_t)buffer[2] << 16) | 
                ((uint32_t)buffer[3] << 24);
    }
    
    return I2C_UTIL_OK;
}

/**
 * @brief Read multiple bytes from I2C device
 */
I2C_Util_Status I2C_ReadBytes(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t length, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL || length == 0) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status;
    
    // Write register address
    status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, &reg_addr, 1, timeout);
    if (status != HAL_OK) {
        return I2C_UTIL_ERROR;
    }
    
    // Read data
    status = HAL_I2C_Master_Receive(hi2c, dev_addr << 1, data, length, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Check if I2C device is present
 */
bool I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint32_t timeout)
{
    if (hi2c == NULL) {
        return false;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(hi2c, dev_addr << 1, 3, timeout);
    
    return (status == HAL_OK);
}

/**
 * @brief Scan I2C bus for connected devices
 */
uint8_t I2C_ScanBus(I2C_HandleTypeDef *hi2c, uint8_t *devices, uint8_t max_devices)
{
    if (hi2c == NULL || devices == NULL || max_devices == 0) {
        return 0;
    }
    
    uint8_t count = 0;
    
    printf("\r\n=== I2C Bus Scan ===\r\n");
    printf("Scanning addresses 0x03 to 0x77...\r\n");
    
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
        if (HAL_I2C_IsDeviceReady(hi2c, addr << 1, 1, 10) == HAL_OK) {
            printf("Device found at address: 0x%02X\r\n", addr);
            
            if (count < max_devices) {
                devices[count] = addr;
                count++;
            }
        }
    }
    
    printf("Total devices found: %d\r\n", count);
    printf("==================\r\n\r\n");
    
    return count;
}

/**
 * @brief Write without register address (direct write)
 */
I2C_Util_Status I2C_WriteRaw(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t *data, uint16_t length, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL || length == 0) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(hi2c, dev_addr << 1, data, length, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}

/**
 * @brief Read without register address (direct read)
 */
I2C_Util_Status I2C_ReadRaw(I2C_HandleTypeDef *hi2c, uint8_t dev_addr, uint8_t *data, uint16_t length, uint32_t timeout)
{
    if (hi2c == NULL || data == NULL || length == 0) {
        return I2C_UTIL_ERROR_PARAM;
    }
    
    if (timeout == 0) {
        timeout = I2C_UTILS_TIMEOUT_MS;
    }
    
    HAL_StatusTypeDef status = HAL_I2C_Master_Receive(hi2c, dev_addr << 1, data, length, timeout);
    
    return (status == HAL_OK) ? I2C_UTIL_OK : I2C_UTIL_ERROR;
}


#if 1 //[[ YI-YOO_ 2025.10.01_BEGIN -- 0


/**
 * @brief I2C 버스 스캔 예제
 */
void Example_I2C_ScanBus(void)
{
    uint8_t found_devices[20];
    uint8_t device_count;
    
    device_count = I2C_ScanBus(&hi2c3, found_devices, 20);
    
    printf("Found %d I2C devices\r\n", device_count);
    for (uint8_t i = 0; i < device_count; i++) {
        printf("  Device %d: 0x%02X\r\n", i+1, found_devices[i]);
    }
}

/**
 * @brief 특정 디바이스 존재 확인 예제
 */
void Example_CheckDevice(void)
{
    uint8_t device_addr = 0x50;  // EEPROM 주소 예제
    
    if (I2C_IsDeviceReady(&hi2c3, device_addr, 100)) {
        printf("Device 0x%02X is ready!\r\n", device_addr);
    } else {
        printf("Device 0x%02X not found!\r\n", device_addr);
    }
}

/**
 * @brief 1바이트 읽기/쓰기 예제 (예: MPU6050 센서)
 */
void Example_MPU6050_ReadWrite(void)
{
    #define MPU6050_ADDR    0x68
    #define MPU6050_WHO_AM_I 0x75
    #define MPU6050_PWR_MGMT_1 0x6B
    
    uint8_t who_am_i;
    I2C_Util_Status status;
    
    // MPU6050 깨우기 (전원 관리 레지스터에 0 쓰기)
    status = I2C_WriteByte(&hi2c3, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00, 0);
    if (status == I2C_UTIL_OK) {
        printf("MPU6050 wake up successful\r\n");
    }
    
    HAL_Delay(100);
    
    // WHO_AM_I 레지스터 읽기
    status = I2C_ReadByte(&hi2c3, MPU6050_ADDR, MPU6050_WHO_AM_I, &who_am_i, 0);
    if (status == I2C_UTIL_OK) {
        printf("MPU6050 WHO_AM_I: 0x%02X (Expected: 0x68)\r\n", who_am_i);
    }
}

/**
 * @brief 2바이트 읽기 예제 (예: 온도 센서, 가속도계)
 */
void Example_ReadTemperature(void)
{
    #define MPU6050_ADDR    0x68
    #define MPU6050_TEMP_OUT_H 0x41
    
    uint16_t temp_raw;
    float temperature;
    
    // 온도 데이터 읽기 (MSB first)
    if (I2C_ReadWord(&hi2c3, MPU6050_ADDR, MPU6050_TEMP_OUT_H, &temp_raw, true, 0) == I2C_UTIL_OK) {
        // MPU6050 온도 계산 공식
        temperature = ((int16_t)temp_raw / 340.0f) + 36.53f;
        printf("Temperature: %.2f°C\r\n", temperature);
    }
}

/**
 * @brief 여러 바이트 연속 읽기 예제 (예: 가속도 X, Y, Z)
 */
void Example_ReadAccelerometer(void)
{
    #define MPU6050_ADDR    0x68
    #define MPU6050_ACCEL_XOUT_H 0x3B
    
    uint8_t accel_data[6];  // X, Y, Z 각 2바이트
    int16_t accel_x, accel_y, accel_z;
    
    if (I2C_ReadBytes(&hi2c3, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, accel_data, 6, 0) == I2C_UTIL_OK) {
        // MSB first로 조합
        accel_x = (int16_t)((accel_data[0] << 8) | accel_data[1]);
        accel_y = (int16_t)((accel_data[2] << 8) | accel_data[3]);
        accel_z = (int16_t)((accel_data[4] << 8) | accel_data[5]);
        
        printf("Accel X: %d, Y: %d, Z: %d\r\n", accel_x, accel_y, accel_z);
    }
}

/**
 * @brief EEPROM 읽기/쓰기 예제
 */
void Example_EEPROM(void)
{
    #define EEPROM_ADDR 0x50
    #define MEM_ADDR    0x10
    
    uint8_t write_data[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    uint8_t read_data[4];
    
    // EEPROM에 데이터 쓰기
    printf("Writing to EEPROM...\r\n");
    if (I2C_WriteBytes(&hi2c3, EEPROM_ADDR, MEM_ADDR, write_data, 4, 0) == I2C_UTIL_OK) {
        printf("Write successful\r\n");
    }
    
    HAL_Delay(10);  // EEPROM 쓰기 대기
    
    // EEPROM에서 데이터 읽기
    printf("Reading from EEPROM...\r\n");
    if (I2C_ReadBytes(&hi2c3, EEPROM_ADDR, MEM_ADDR, read_data, 4, 0) == I2C_UTIL_OK) {
        printf("Read data: 0x%02X 0x%02X 0x%02X 0x%02X\r\n", 
               read_data[0], read_data[1], read_data[2], read_data[3]);
    }
}

/**
 * @brief 여러 I2C 디바이스 동시 사용 예제
 */
void Example_MultipleDevices(void)
{
    // ADS1015 (기존 코드 사용)
    float voltage_ch01, voltage_ch23;
    ADS1015_ReadBothChannels(&voltage_ch01, &voltage_ch23);
    printf("ADS1015 - CH01: %.4fV, CH23: %.4fV\r\n", voltage_ch01, voltage_ch23);
    
    // MPU6050 센서
    uint8_t mpu_who_am_i;
    if (I2C_ReadByte(&hi2c3, 0x68, 0x75, &mpu_who_am_i, 0) == I2C_UTIL_OK) {
        printf("MPU6050 WHO_AM_I: 0x%02X\r\n", mpu_who_am_i);
    }
    
    // 다른 센서
    uint8_t sensor_data;
    if (I2C_ReadByte(&hi2c3, 0x50, 0x00, &sensor_data, 0) == I2C_UTIL_OK) {
        printf("Sensor data: 0x%02X\r\n", sensor_data);
    }
}

/**
 * @brief Raw 읽기/쓰기 예제 (레지스터 주소 없는 경우)
 */
void Example_RawAccess(void)
{
    #define SIMPLE_DEVICE_ADDR 0x40
    
    uint8_t command[2] = {0x01, 0xFF};
    uint8_t response[4];
    
    // 레지스터 주소 없이 직접 쓰기
    if (I2C_WriteRaw(&hi2c3, SIMPLE_DEVICE_ADDR, command, 2, 0) == I2C_UTIL_OK) {
        printf("Raw write successful\r\n");
    }
    
    HAL_Delay(10);
    
    // 레지스터 주소 없이 직접 읽기
    if (I2C_ReadRaw(&hi2c3, SIMPLE_DEVICE_ADDR, response, 4, 0) == I2C_UTIL_OK) {
        printf("Raw read: 0x%02X 0x%02X 0x%02X 0x%02X\r\n", 
               response[0], response[1], response[2], response[3]);
    }
}

/**
 * @brief main.c의 ProcessCommand에 추가할 I2C 테스트 명령어
 */
void ProcessCommand_I2C_Test(uint8_t cmd)
{
    switch(cmd)
    {
        case 'i':  // I2C 버스 스캔
        case 'I':
            printf("\r\n=== I2C Bus Scan ===\r\n");
            Example_I2C_ScanBus();
            break;
            
        case 'k':  // I2C 디바이스 체크
        case 'K':
            printf("\r\n=== I2C Device Check ===\r\n");
            printf("Checking ADS1015 (0x48)...\r\n");
            if (I2C_IsDeviceReady(&hi2c3, 0x48, 100)) {
                printf("  ADS1015 is ready!\r\n");
            } else {
                printf("  ADS1015 not found!\r\n");
            }
            
            printf("Checking MPU6050 (0x68)...\r\n");
            if (I2C_IsDeviceReady(&hi2c3, 0x68, 100)) {
                printf("  MPU6050 is ready!\r\n");
            } else {
                printf("  MPU6050 not found!\r\n");
            }
            break;
            
        default:
            // 다른 명령어는 기존 ProcessCommand로
            break;
    }
}

/**
 * @brief 간단한 I2C 읽기/쓰기 함수 (main.c에 추가용)
 */
void Test_I2C_ReadWrite(uint8_t dev_addr, uint8_t reg_addr)
{
    uint8_t data;
    
    printf("\r\nTesting I2C Device 0x%02X Register 0x%02X\r\n", dev_addr, reg_addr);
    
    // 읽기 테스트
    if (I2C_ReadByte(&hi2c3, dev_addr, reg_addr, &data, 0) == I2C_UTIL_OK) {
        printf("Read: 0x%02X\r\n", data);
    } else {
        printf("Read failed!\r\n");
    }
    
    // 쓰기 테스트 (주의: 실제 디바이스에 맞게 수정 필요)
    // if (I2C_WriteByte(&hi2c3, dev_addr, reg_addr, 0x55, 0) == I2C_UTIL_OK) {
    //     printf("Write successful\r\n");
    // }
}
#endif //]] YI-YOO_ 2025.10.01_END -- 0



