/**
  ******************************************************************************
  * @file    ads1015.c
  * @brief   ADS1015 12-bit ADC Driver Implementation for STM32F303
  ******************************************************************************
  */

#include "ads1015.h"
#include "main.h"

/* Private macros */
#define ADS1015_CONVERSION_DELAY    10   // ms, conversion delay
#define ADS1015_DEFAULT_TIMEOUT     100  // ms, default I2C timeout

ADS1015_HandleTypeDef hads1015;


/* Private functions */
static uint16_t ADS1015_BuildConfig(ADS1015_HandleTypeDef *hads, uint16_t mux);

/**
 * @brief Initialize ADS1015 ADC
 * @param hads: ADS1015 handle
 * @param hi2c: I2C handle
 * @param address: I2C address of ADS1015
 * @retval ADS1015_Status
 */
ADS1015_Status ADS1015_Init(ADS1015_HandleTypeDef *hads, I2C_HandleTypeDef *hi2c, uint8_t address)
{
    if (hads == NULL || hi2c == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    // Initialize handle
    hads->hi2c = hi2c;
    hads->address = address << 1;  // Convert to 8-bit address
    hads->gain = ADS1015_GAIN_SIXTEEN;  // Default +/-0.256V
    hads->data_rate = ADS1015_RATE_1600SPS;  // Default 1600 SPS
    hads->continuous_mode = false;
    hads->timeout_ms = ADS1015_DEFAULT_TIMEOUT;
    
    // Build default configuration
    hads->config = ADS1015_MUX_DIFF_0_1 |     // Default to differential 0-1
                   ADS1015_PGA_2_048V |        // +/-2.048V range
                   ADS1015_MODE_SINGLE |       // Single-shot mode
                   ADS1015_DR_1600SPS |        // 1600 SPS
                   ADS1015_COMP_MODE_TRAD |    // Traditional comparator
                   ADS1015_COMP_POL_LOW |      // Active low
                   ADS1015_COMP_LAT_OFF |      // Non-latching
                   ADS1015_COMP_QUE_DIS;       // Disable comparator
    
    // Test communication
    uint16_t test_value;
    if (ADS1015_ReadRegister(hads, ADS1015_REG_CONFIG, &test_value) != ADS1015_OK) {
        return ADS1015_ERROR_I2C;
    }
    
    // Write default configuration
    return ADS1015_WriteRegister(hads, ADS1015_REG_CONFIG, hads->config);
}

/**
 * @brief Reset ADS1015 to default state
 */
ADS1015_Status ADS1015_Reset(ADS1015_HandleTypeDef *hads)
{
    if (hads == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    // Reset to default configuration
    hads->config = 0x8583;  // Default power-on value
    return ADS1015_WriteRegister(hads, ADS1015_REG_CONFIG, hads->config);
}

/**
 * @brief Set gain (PGA) setting
 */
ADS1015_Status ADS1015_SetGain(ADS1015_HandleTypeDef *hads, ADS1015_Gain gain)
{
    if (hads == NULL || gain > ADS1015_GAIN_SIXTEEN) {
        return ADS1015_ERROR_PARAM;
    }
    
    hads->gain = gain;
    
    // Clear PGA bits and set new gain
    hads->config &= ~0x0E00;  // Clear bits 11-9
    
    switch(gain) {
        case ADS1015_GAIN_TWOTHIRDS:
            hads->config |= ADS1015_PGA_6_144V;
            break;
        case ADS1015_GAIN_ONE:
            hads->config |= ADS1015_PGA_4_096V;
            break;
        case ADS1015_GAIN_TWO:
            hads->config |= ADS1015_PGA_2_048V;
            break;
        case ADS1015_GAIN_FOUR:
            hads->config |= ADS1015_PGA_1_024V;
            break;
        case ADS1015_GAIN_EIGHT:
            hads->config |= ADS1015_PGA_0_512V;
            break;
        case ADS1015_GAIN_SIXTEEN:
            hads->config |= ADS1015_PGA_0_256V;
            break;
    }
    
    return ADS1015_OK;
}

/**
 * @brief Set data rate
 */
ADS1015_Status ADS1015_SetDataRate(ADS1015_HandleTypeDef *hads, ADS1015_DataRate rate)
{
    if (hads == NULL || rate > ADS1015_RATE_3300SPS) {
        return ADS1015_ERROR_PARAM;
    }
    
    hads->data_rate = rate;
    
    // Clear data rate bits and set new rate
    hads->config &= ~0x00E0;  // Clear bits 7-5
    
    switch(rate) {
        case ADS1015_RATE_128SPS:
            hads->config |= ADS1015_DR_128SPS;
            break;
        case ADS1015_RATE_250SPS:
            hads->config |= ADS1015_DR_250SPS;
            break;
        case ADS1015_RATE_490SPS:
            hads->config |= ADS1015_DR_490SPS;
            break;
        case ADS1015_RATE_920SPS:
            hads->config |= ADS1015_DR_920SPS;
            break;
        case ADS1015_RATE_1600SPS:
            hads->config |= ADS1015_DR_1600SPS;
            break;
        case ADS1015_RATE_2400SPS:
            hads->config |= ADS1015_DR_2400SPS;
            break;
        case ADS1015_RATE_3300SPS:
            hads->config |= ADS1015_DR_3300SPS;
            break;
    }
    
    return ADS1015_OK;
}

/**
 * @brief Set operating mode (continuous or single-shot)
 */
ADS1015_Status ADS1015_SetMode(ADS1015_HandleTypeDef *hads, bool continuous)
{
    if (hads == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    hads->continuous_mode = continuous;
    
    // Clear mode bit and set new mode
    hads->config &= ~0x0100;  // Clear bit 8
    
    if (continuous) {
        hads->config |= ADS1015_MODE_CONTINUOUS;
    } else {
        hads->config |= ADS1015_MODE_SINGLE;
    }
    
    return ADS1015_OK;
}

/**
 * @brief Build configuration register value
 */
static uint16_t ADS1015_BuildConfig(ADS1015_HandleTypeDef *hads, uint16_t mux)
{
    uint16_t config = hads->config;
    
    // Clear MUX bits and set new channel
    config &= ~0x7000;  // Clear bits 14-12
    config |= mux;
    
    // Set start conversion bit for single-shot mode
    if (!hads->continuous_mode) {
        config |= ADS1015_OS_START_SINGLE;
    }
    
    return config;
}

/**
 * @brief Read single channel (single-ended or differential)
 */
ADS1015_Status ADS1015_ReadChannel(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel, int16_t *value)
{
    if (hads == NULL || value == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    uint16_t mux = 0;
    
    // Select channel
    switch(channel) {
        case ADS1015_CHANNEL_0:
            mux = ADS1015_MUX_SINGLE_0;
            break;
        case ADS1015_CHANNEL_1:
            mux = ADS1015_MUX_SINGLE_1;
            break;
        case ADS1015_CHANNEL_2:
            mux = ADS1015_MUX_SINGLE_2;
            break;
        case ADS1015_CHANNEL_3:
            mux = ADS1015_MUX_SINGLE_3;
            break;
        case ADS1015_DIFF_0_1:
            mux = ADS1015_MUX_DIFF_0_1;
            break;
        case ADS1015_DIFF_0_3:
            mux = ADS1015_MUX_DIFF_0_3;
            break;
        case ADS1015_DIFF_1_3:
            mux = ADS1015_MUX_DIFF_1_3;
            break;
        case ADS1015_DIFF_2_3:
            mux = ADS1015_MUX_DIFF_2_3;
            break;
        default:
            return ADS1015_ERROR_PARAM;
    }
    
    // Build and write configuration
    uint16_t config = ADS1015_BuildConfig(hads, mux);
    ADS1015_Status status = ADS1015_WriteRegister(hads, ADS1015_REG_CONFIG, config);
    if (status != ADS1015_OK) {
        return status;
    }
    
    // Wait for conversion to complete
    if (!hads->continuous_mode) {
        // Calculate delay based on data rate
        uint32_t delay_ms = 1;
        switch(hads->data_rate) {
            case ADS1015_RATE_128SPS:  delay_ms = 9; break;
            case ADS1015_RATE_250SPS:  delay_ms = 5; break;
            case ADS1015_RATE_490SPS:  delay_ms = 3; break;
            case ADS1015_RATE_920SPS:  delay_ms = 2; break;
            case ADS1015_RATE_1600SPS: delay_ms = 1; break;
            case ADS1015_RATE_2400SPS: delay_ms = 1; break;
            case ADS1015_RATE_3300SPS: delay_ms = 1; break;
        }
        HAL_Delay(delay_ms);
        
        // Wait for conversion complete bit
        uint32_t tickstart = HAL_GetTick();
        uint16_t config_reg;
        do {
            status = ADS1015_ReadRegister(hads, ADS1015_REG_CONFIG, &config_reg);
            if (status != ADS1015_OK) {
                return status;
            }
            
            if ((HAL_GetTick() - tickstart) > hads->timeout_ms) {
                return ADS1015_ERROR_TIMEOUT;
            }
        } while ((config_reg & ADS1015_OS_START_SINGLE) == 0);
    }
    
    // Read conversion result
    uint16_t raw_data;
    status = ADS1015_ReadRegister(hads, ADS1015_REG_CONVERSION, &raw_data);
    if (status != ADS1015_OK) {
        return status;
    }
    
    // ADS1015 is 12-bit, data is in upper 12 bits, shift right by 4
    *value = (int16_t)(raw_data >> 4);
    
    // Sign extend for negative values
    if (*value > 0x7FF) {
        *value |= 0xF000;
    }
    
    return ADS1015_OK;
}

/**
 * @brief Read channel and convert to voltage
 */
ADS1015_Status ADS1015_ReadVoltage(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel, float *voltage)
{
    if (hads == NULL || voltage == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    int16_t raw_value;
    ADS1015_Status status = ADS1015_ReadChannel(hads, channel, &raw_value);
    if (status != ADS1015_OK) {
        return status;
    }
    
    *voltage = ADS1015_ConvertToVoltage(hads, raw_value);
    return ADS1015_OK;
}


/**
 * @brief Read differential voltage 0-1
 */
ADS1015_Status ADS1015_ReadDifferentialVoltage_0_1(ADS1015_HandleTypeDef *hads, float *voltage)
{
    return ADS1015_ReadVoltage(hads, ADS1015_DIFF_0_1, voltage);
}

/**
 * @brief Read differential voltage 2-3
 */
ADS1015_Status ADS1015_ReadDifferentialVoltage_2_3(ADS1015_HandleTypeDef *hads, float *voltage)
{
    return ADS1015_ReadVoltage(hads, ADS1015_DIFF_2_3, voltage);
}

/**
 * @brief Start continuous conversion mode
 */
ADS1015_Status ADS1015_StartContinuous(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel)
{
    if (hads == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    // Set continuous mode
    ADS1015_SetMode(hads, true);
    
    // Select channel and start conversion
    uint16_t mux = 0;
    switch(channel) {
        case ADS1015_CHANNEL_0:
            mux = ADS1015_MUX_SINGLE_0;
            break;
        case ADS1015_CHANNEL_1:
            mux = ADS1015_MUX_SINGLE_1;
            break;
        case ADS1015_CHANNEL_2:
            mux = ADS1015_MUX_SINGLE_2;
            break;
        case ADS1015_CHANNEL_3:
            mux = ADS1015_MUX_SINGLE_3;
            break;
        case ADS1015_DIFF_0_1:
            mux = ADS1015_MUX_DIFF_0_1;
            break;
        case ADS1015_DIFF_0_3:
            mux = ADS1015_MUX_DIFF_0_3;
            break;
        case ADS1015_DIFF_1_3:
            mux = ADS1015_MUX_DIFF_1_3;
            break;
        case ADS1015_DIFF_2_3:
            mux = ADS1015_MUX_DIFF_2_3;
            break;
        default:
            return ADS1015_ERROR_PARAM;
    }
    
    uint16_t config = ADS1015_BuildConfig(hads, mux);
    return ADS1015_WriteRegister(hads, ADS1015_REG_CONFIG, config);
}

/**
 * @brief Stop continuous conversion mode
 */
ADS1015_Status ADS1015_StopContinuous(ADS1015_HandleTypeDef *hads)
{
    if (hads == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    // Set single-shot mode
    return ADS1015_SetMode(hads, false);
}

/**
 * @brief Get last conversion result (for continuous mode)
 */
ADS1015_Status ADS1015_GetLastConversion(ADS1015_HandleTypeDef *hads, int16_t *value)
{
    if (hads == NULL || value == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    uint16_t raw_data;
    ADS1015_Status status = ADS1015_ReadRegister(hads, ADS1015_REG_CONVERSION, &raw_data);
    if (status != ADS1015_OK) {
        return status;
    }
    
    // ADS1015 is 12-bit, data is in upper 12 bits
    *value = (int16_t)(raw_data >> 4);
    
    // Sign extend for negative values
    if (*value > 0x7FF) {
        *value |= 0xF000;
    }
    
    return ADS1015_OK;
}

/**
 * @brief Check if conversion is ready
 */
bool ADS1015_IsConversionReady(ADS1015_HandleTypeDef *hads)
{
    if (hads == NULL) {
        return false;
    }
    
    uint16_t config;
    if (ADS1015_ReadRegister(hads, ADS1015_REG_CONFIG, &config) != ADS1015_OK) {
        return false;
    }
    
    // Check OS bit (bit 15)
    return (config & ADS1015_OS_START_SINGLE) != 0;
}

/**
 * @brief Write register
 */
ADS1015_Status ADS1015_WriteRegister(ADS1015_HandleTypeDef *hads, uint8_t reg, uint16_t value)
{
    if (hads == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    uint8_t data[3];
    data[0] = reg;
    data[1] = (uint8_t)(value >> 8);    // MSB first
    data[2] = (uint8_t)(value & 0xFF);  // LSB
    
    HAL_StatusTypeDef hal_status = HAL_I2C_Master_Transmit(hads->hi2c, hads->address, data, 3, hads->timeout_ms);
    
    return (hal_status == HAL_OK) ? ADS1015_OK : ADS1015_ERROR_I2C;
}

/**
 * @brief Read register
 */
ADS1015_Status ADS1015_ReadRegister(ADS1015_HandleTypeDef *hads, uint8_t reg, uint16_t *value)
{
    if (hads == NULL || value == NULL) {
        return ADS1015_ERROR_PARAM;
    }
    
    uint8_t data[2];
    
    // Write register address
    HAL_StatusTypeDef hal_status = HAL_I2C_Master_Transmit(hads->hi2c, hads->address, &reg, 1, hads->timeout_ms);
    if (hal_status != HAL_OK) {
        return ADS1015_ERROR_I2C;
    }
    
    // Read register value
    hal_status = HAL_I2C_Master_Receive(hads->hi2c, hads->address, data, 2, hads->timeout_ms);
    if (hal_status != HAL_OK) {
        return ADS1015_ERROR_I2C;
    }
    
    // Combine MSB and LSB
    *value = ((uint16_t)data[0] << 8) | data[1];
    
    return ADS1015_OK;
}

/**
 * @brief Convert raw ADC value to voltage
 */
float ADS1015_ConvertToVoltage(ADS1015_HandleTypeDef *hads, int16_t raw_value)
{
    if (hads == NULL) {
        return 0.0f;
    }
    
    float lsb_size;
    
    // Calculate LSB size based on gain setting
    switch(hads->gain) {
        case ADS1015_GAIN_TWOTHIRDS:
            lsb_size = 3.0f;     // 6.144V / 2048 = 3mV
            break;
        case ADS1015_GAIN_ONE:
            lsb_size = 2.0f;     // 4.096V / 2048 = 2mV
            break;
        case ADS1015_GAIN_TWO:
            lsb_size = 1.0f;     // 2.048V / 2048 = 1mV
            break;
        case ADS1015_GAIN_FOUR:
            lsb_size = 0.5f;     // 1.024V / 2048 = 0.5mV
            break;
        case ADS1015_GAIN_EIGHT:
            lsb_size = 0.25f;    // 0.512V / 2048 = 0.25mV
            break;
        case ADS1015_GAIN_SIXTEEN:
            lsb_size = 0.125f;   // 0.256V / 2048 = 0.125mV
            break;
        default:
            lsb_size = 1.0f;
            break;
    }
    
    // Convert to voltage (mV to V)
    return (float)raw_value * lsb_size / 1000.0f;
}















/**
 * @brief 데드존 적용 함수
 * @param value: 입력값
 * @return 데드존이 적용된 출력값
 */
float ADS1015_ApplyDeadzone(float value)
{
    if (!g_deadzone_enable) {
        return value;  // 데드존 비활성화시 원래값 반환
    }
    
    if (value >= -g_deadzone_threshold && value <= g_deadzone_threshold) {
        return 0.0f;  // 데드존 범위 내면 0 반환
    }
    
    return value;  // 데드존 범위 밖이면 원래값 반환
}

/**
 * @param threshold: 데드존 임계값 (예: 0.00013)
 * @param enable: 데드존 활성화 여부
 */
void ADS1015_SetDeadzone(float threshold, bool enable)
{
    g_deadzone_threshold = threshold;
    g_deadzone_enable = enable;
}



/**
 * @note 여러 번 샘플링하여 평균값을 offset으로 설정
 */
void ADS1015_AutoZeroCalibration(void)
{
    const uint8_t SAMPLE_COUNT = 50;  // 샘플링 횟수
    float sum_ch01 = 0.0f;
    float sum_ch23 = 0.0f;
    float temp_ch01, temp_ch23;
    uint8_t valid_samples = 0;
       
    // 안정화를 위한 초기 대기
    HAL_Delay(100);
    
    // 여러 번 샘플링하여 평균 계산
    for (uint8_t i = 0; i < SAMPLE_COUNT; i++) {
        if (ADS1015_ReadBothChannels(&temp_ch01, &temp_ch23) == HAL_OK) {
            sum_ch01 += temp_ch01;
            sum_ch23 += temp_ch23;
            valid_samples++;
		}
        
        HAL_Delay(5);
    }
    
    if (valid_samples > 0) {
        // 평균값을 offset으로 설정
        g_voltage_offset_ch01 = sum_ch01 / valid_samples;
        g_voltage_offset_ch23 = sum_ch23 / valid_samples;
        g_auto_zero_mode = true;
        
//        printf("Calibration completed with %d valid samples\r\n", valid_samples);
//        printf("CH0-1 Offset: %.4fV\r\n", g_voltage_offset_ch01);
//        printf("CH2-3 Offset: %.4fV\r\n", g_voltage_offset_ch23);
//        printf("Auto zero mode: ENABLED\r\n");
    } 
	else {
        printf("Calibration failed - no valid samples!\r\n");
        g_auto_zero_mode = false;
    }
}

/**
 * @brief 수동으로 offset 값 설정 하는 함수 
 * @param offset_ch01: CH0-1 offset 값
 * @param offset_ch23: CH2-3 offset 값
 */
void ADS1015_SetOffsetValues(float offset_ch01, float offset_ch23)
{
    g_voltage_offset_ch01 = offset_ch01;
    g_voltage_offset_ch23 = offset_ch23;
    g_auto_zero_mode = true;
    
//    printf("Manual offset set - CH01: %.4fV, CH23: %.4fV\r\n", offset_ch01, offset_ch23);
}

/**
 * @brief Offset이 적용된 보정된 값 읽기
 * @param calibrated_ch01: 보정된 CH0-1 값 저장 포인터
 * @param calibrated_ch23: 보정된 CH2-3 값 저장 포인터
 */
void ADS1015_GetCalibratedValues(float *calibrated_ch01, float *calibrated_ch23)
{
    float raw_ch01, raw_ch23;
    float temp_ch01, temp_ch23;
    
    if (ADS1015_ReadBothChannels(&raw_ch01, &raw_ch23) == HAL_OK) {
        if (g_auto_zero_mode) {
            temp_ch01 = raw_ch01 - g_voltage_offset_ch01;
            temp_ch23 = raw_ch23 - g_voltage_offset_ch23;
        } else {
            temp_ch01 = raw_ch01;
            temp_ch23 = raw_ch23;
        }
        
        // 데드존 적용
        *calibrated_ch01 = ADS1015_ApplyDeadzone(temp_ch01);
        *calibrated_ch23 = ADS1015_ApplyDeadzone(temp_ch23);
    } 
	else {
        *calibrated_ch01 = 0.0f;
        *calibrated_ch23 = 0.0f;
    }
}


/**
 * @brief Offset 값 초기화
 */
void ADS1015_ResetOffset(void)
{
    g_voltage_offset_ch01 = 0.0f;
    g_voltage_offset_ch23 = 0.0f;
    g_auto_zero_mode = false;
}

void Read_ADS1015_Differential_WithOffset(void)
{
    ADS1015_Status status;
    float raw_ch01_temp, raw_ch23_temp;
    float calibrated_ch01, calibrated_ch23;
    
    // 차동 채널 0-1 읽기
    status = ADS1015_ReadDifferentialVoltage_0_1(&hads1015, &raw_ch01_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch01 = raw_ch01_temp - g_voltage_offset_ch01;
        } else {
            calibrated_ch01 = raw_ch01_temp;
        }
        // 데드존 적용
        voltage_ch01 = ADS1015_ApplyDeadzone(calibrated_ch01);
    }
    
    // 차동 채널 2-3 읽기
    status = ADS1015_ReadDifferentialVoltage_2_3(&hads1015, &raw_ch23_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch23 = raw_ch23_temp - g_voltage_offset_ch23;
        } else {
            calibrated_ch23 = raw_ch23_temp;
        }
        // 데드존 적용
        voltage_ch23 = ADS1015_ApplyDeadzone(calibrated_ch23);
    }
}




/**
 * @brief 빠른 초기화 및 테스트 함수
 * @note main()의 초기화 부분에서 한 번만 호출
 */
void ADS1015_QuickInit(void)
{
    // ADS1015 초기화
    if (ADS1015_Init(&hads1015, &hi2c3, ADS1015_DEFAULT_ADDR) != ADS1015_OK) {
        Error_Handler();
    }
    
    // 기본 설정
    ADS1015_SetGain(&hads1015, ADS1015_GAIN_TWO);         // +/-2.048V
    ADS1015_SetDataRate(&hads1015, ADS1015_RATE_1600SPS); // 1600 SPS
}

/**
 * @brief 차동 채널 0-1 빠른 읽기
 * @retval 전압값 (V)
 */
float ADS1015_QuickRead_CH01(void)
{
    float voltage = 0.0f;
    ADS1015_ReadDifferentialVoltage_0_1(&hads1015, &voltage);
    return voltage;
}

/**
 * @brief 차동 채널 2-3 빠른 읽기
 * @retval 전압값 (V)
 */
float ADS1015_QuickRead_CH23(void)
{
    float voltage = 0.0f;
    ADS1015_ReadDifferentialVoltage_2_3(&hads1015, &voltage);
    return voltage;
}

/**
 * @brief 두 차동 채널 동시 읽기
 * @param ch01: 채널 0-1 전압 저장 포인터
 * @param ch23: 채널 2-3 전압 저장 포인터
 * @retval HAL_OK or HAL_ERROR
 */
HAL_StatusTypeDef ADS1015_ReadBothChannels(float *ch01, float *ch23)
{
    if (ADS1015_ReadDifferentialVoltage_0_1(&hads1015, ch01) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    if (ADS1015_ReadDifferentialVoltage_2_3(&hads1015, ch23) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    return HAL_OK;
}


/**
 * @brief 차동 채널 0-1과 2-3을 읽는 함수
 */
void Read_ADS1015_Differential(void)
{
    ADS1015_Status status;
    
    // 차동 채널 0-1 읽기
    status = ADS1015_ReadDifferentialVoltage_0_1(&hads1015, (float*)&voltage_ch01);
    
    // 차동 채널 2-3 읽기
    status = ADS1015_ReadDifferentialVoltage_2_3(&hads1015, (float*)&voltage_ch23);
}

/**
 * @brief 연속 읽기 모드 시작
 */
void Start_ADS1015_Continuous(void)
{
    // 채널 0-1을 연속 모드 시작
    if (ADS1015_StartContinuous(&hads1015, ADS1015_DIFF_0_1) == ADS1015_OK) {
        printf("Started continuous mode on CH0-1\r\n");
    }
}

/**
 * @brief 연속 모드에서 데이터 읽기
 */
void Read_ADS1015_Continuous(void)
{
    int16_t value;
    if (ADS1015_GetLastConversion(&hads1015, &value) == ADS1015_OK) {
        float voltage = ADS1015_ConvertToVoltage(&hads1015, value);
//        printf("Continuous: %.3fV (Raw: %d)\r\n", voltage, value);
    }
}

/**
 * @brief 모든 채널 읽기 (싱글엔드 모드)
 * @retval None
 */
void Read_All_SingleEnded_Channels(void)
{
    float voltage;
    ADS1015_Status status;
    
    for (int ch = 0; ch < 4; ch++) {
        status = ADS1015_ReadVoltage(&hads1015, (ADS1015_Channel)ch, &voltage);
        if (status == ADS1015_OK) {
//            printf("CH%d: %.3fV\r\n", ch, voltage);
        }
    }
}


/**
 * @brief 4개 채널 모두 읽기 (Single-Ended)
 * @param ch0~ch3: 각 채널 전압 저장 포인터
 * @retval HAL_OK or HAL_ERROR
 */
HAL_StatusTypeDef ADS1015_ReadAllChannels(float *ch0, float *ch1, float *ch2, float *ch3)
{
    if (ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_0, ch0) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    if (ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_1, ch1) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    if (ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_2, ch2) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    if (ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_3, ch3) != ADS1015_OK) {
        return HAL_ERROR;
    }
    
    return HAL_OK;
}

/**
 * @brief Offset이 적용된 4채널 읽기
 */
void ADS1015_ReadAllChannels_WithOffset(void)
{
    ADS1015_Status status;
    float raw_ch0_temp, raw_ch1_temp, raw_ch2_temp, raw_ch3_temp;
    float calibrated_ch0, calibrated_ch1, calibrated_ch2, calibrated_ch3;
    
    // 채널 0 읽기
    status = ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_0, &raw_ch0_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch0 = raw_ch0_temp - g_voltage_offset_ch0;
        } 
		else {
            calibrated_ch0 = raw_ch0_temp;
        }
        voltage_ch0 = ADS1015_ApplyDeadzone(calibrated_ch0);
    }
    
    // 채널 1 읽기
    status = ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_1, &raw_ch1_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch1 = raw_ch1_temp - g_voltage_offset_ch1;
        } 
		else {
            calibrated_ch1 = raw_ch1_temp;
        }
        voltage_ch1 = ADS1015_ApplyDeadzone(calibrated_ch1);
    }
    
    // 채널 2 읽기
    status = ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_2, &raw_ch2_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch2 = raw_ch2_temp - g_voltage_offset_ch2;
        } 
		else {
            calibrated_ch2 = raw_ch2_temp;
        }
        voltage_ch2 = ADS1015_ApplyDeadzone(calibrated_ch2);
    }
    
    // 채널 3 읽기
    status = ADS1015_ReadVoltage(&hads1015, ADS1015_CHANNEL_3, &raw_ch3_temp);
    if (status == ADS1015_OK) {
        if (g_auto_zero_mode) {
            calibrated_ch3 = raw_ch3_temp - g_voltage_offset_ch3;
        } 
		else {
            calibrated_ch3 = raw_ch3_temp;
        }
        voltage_ch3 = ADS1015_ApplyDeadzone(calibrated_ch3);
    }
}

/**
 * @brief 4채널 자동 영점 조정
 * @note 여러 번 샘플링하여 평균값을 offset으로 설정
 */
void ADS1015_AutoZeroCalibration_AllChannels(void)
{
    const uint8_t SAMPLE_COUNT = 50;
    float sum_ch0 = 0.0f, sum_ch1 = 0.0f, sum_ch2 = 0.0f, sum_ch3 = 0.0f;
    float temp_ch0, temp_ch1, temp_ch2, temp_ch3;
    uint8_t valid_samples = 0;
    
    printf("Starting 4-channel calibration...\r\n");
    
    // 안정화를 위한 초기 대기
    HAL_Delay(100);
    
    // 여러 번 샘플링하여 평균 계산
    for (uint8_t i = 0; i < SAMPLE_COUNT; i++) {
        if (ADS1015_ReadAllChannels(&temp_ch0, &temp_ch1, &temp_ch2, &temp_ch3) == HAL_OK) {
            sum_ch0 += temp_ch0;
            sum_ch1 += temp_ch1;
            sum_ch2 += temp_ch2;
            sum_ch3 += temp_ch3;
            valid_samples++;
        }
        HAL_Delay(5);
    }
    
    if (valid_samples > 0) {
        // 평균값을 offset으로 설정
        g_voltage_offset_ch0 = sum_ch0 / valid_samples;
        g_voltage_offset_ch1 = sum_ch1 / valid_samples;
        g_voltage_offset_ch2 = sum_ch2 / valid_samples;
        g_voltage_offset_ch3 = sum_ch3 / valid_samples;
        g_auto_zero_mode = true;
        
//        printf("Calibration completed with %d valid samples\r\n", valid_samples);
//        printf("CH0 Offset: %.4fV\r\n", g_voltage_offset_ch0);
//        printf("CH1 Offset: %.4fV\r\n", g_voltage_offset_ch1);
//        printf("CH2 Offset: %.4fV\r\n", g_voltage_offset_ch2);
//        printf("CH3 Offset: %.4fV\r\n", g_voltage_offset_ch3);
//        printf("Auto zero mode: ENABLED\r\n");
    } 
	else {
//        printf("Calibration failed - no valid samples!\r\n");
        g_auto_zero_mode = false;
    }
}

/**
 * @brief 수동으로 4채널 offset 값 설정
 */
void ADS1015_SetOffset_AllChannels(float offset_ch0, float offset_ch1, 
                                    float offset_ch2, float offset_ch3)
{
    g_voltage_offset_ch0 = offset_ch0;
    g_voltage_offset_ch1 = offset_ch1;
    g_voltage_offset_ch2 = offset_ch2;
    g_voltage_offset_ch3 = offset_ch3;
    g_auto_zero_mode = true;
    
//    printf("Manual offset set:\r\n");
//    printf("  CH0: %.4fV, CH1: %.4fV\r\n", offset_ch0, offset_ch1);
//    printf("  CH2: %.4fV, CH3: %.4fV\r\n", offset_ch2, offset_ch3);
}





