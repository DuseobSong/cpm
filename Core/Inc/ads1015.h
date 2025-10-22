/**
  ******************************************************************************
  * @file    ads1015.h
  * @brief   ADS1015 12-bit ADC Driver Header for STM32F303
  ******************************************************************************
  */

#ifndef __ADS1015_H
#define __ADS1015_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f3xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "main.h"

/* ADS1015 I2C Address Options */
#define ADS1015_ADDR_GND    0x48  // ADDR pin connected to GND
#define ADS1015_ADDR_VDD    0x49  // ADDR pin connected to VDD
#define ADS1015_ADDR_SDA    0x4A  // ADDR pin connected to SDA
#define ADS1015_ADDR_SCL    0x4B  // ADDR pin connected to SCL

/* Default Address */
#define ADS1015_DEFAULT_ADDR    ADS1015_ADDR_GND

/* ADS1015 Registers */
#define ADS1015_REG_CONVERSION  0x00  // Conversion register
#define ADS1015_REG_CONFIG      0x01  // Config register
#define ADS1015_REG_LO_THRESH   0x02  // Lo threshold register
#define ADS1015_REG_HI_THRESH   0x03  // Hi threshold register

/* Config Register Bit Definitions */

// Operational Status (Bit 15)
#define ADS1015_OS_INACTIVE     0x0000
#define ADS1015_OS_START_SINGLE 0x8000

// Input Multiplexer Configuration (Bits 14-12)
#define ADS1015_MUX_DIFF_0_1    0x0000  // Differential P = AIN0, N = AIN1
#define ADS1015_MUX_DIFF_0_3    0x1000  // Differential P = AIN0, N = AIN3
#define ADS1015_MUX_DIFF_1_3    0x2000  // Differential P = AIN1, N = AIN3
#define ADS1015_MUX_DIFF_2_3    0x3000  // Differential P = AIN2, N = AIN3
#define ADS1015_MUX_SINGLE_0    0x4000  // Single-ended AIN0
#define ADS1015_MUX_SINGLE_1    0x5000  // Single-ended AIN1
#define ADS1015_MUX_SINGLE_2    0x6000  // Single-ended AIN2
#define ADS1015_MUX_SINGLE_3    0x7000  // Single-ended AIN3

// Programmable Gain Amplifier (Bits 11-9)
#define ADS1015_PGA_6_144V      0x0000  // +/-6.144V range
#define ADS1015_PGA_4_096V      0x0200  // +/-4.096V range
#define ADS1015_PGA_2_048V      0x0400  // +/-2.048V range (default)
#define ADS1015_PGA_1_024V      0x0600  // +/-1.024V range
#define ADS1015_PGA_0_512V      0x0800  // +/-0.512V range
#define ADS1015_PGA_0_256V      0x0A00  // +/-0.256V range

// Operating Mode (Bit 8)
#define ADS1015_MODE_CONTINUOUS 0x0000  // Continuous conversion mode
#define ADS1015_MODE_SINGLE     0x0100  // Single-shot mode (default)

// Data Rate (Bits 7-5)
#define ADS1015_DR_128SPS       0x0000  // 128 samples per second
#define ADS1015_DR_250SPS       0x0020  // 250 samples per second
#define ADS1015_DR_490SPS       0x0040  // 490 samples per second
#define ADS1015_DR_920SPS       0x0060  // 920 samples per second
#define ADS1015_DR_1600SPS      0x0080  // 1600 samples per second (default)
#define ADS1015_DR_2400SPS      0x00A0  // 2400 samples per second
#define ADS1015_DR_3300SPS      0x00C0  // 3300 samples per second

// Comparator Mode (Bit 4)
#define ADS1015_COMP_MODE_TRAD  0x0000  // Traditional comparator
#define ADS1015_COMP_MODE_WINDOW 0x0010  // Window comparator

// Comparator Polarity (Bit 3)
#define ADS1015_COMP_POL_LOW    0x0000  // Active low
#define ADS1015_COMP_POL_HIGH   0x0008  // Active high

// Comparator Latch (Bit 2)
#define ADS1015_COMP_LAT_OFF    0x0000  // Non-latching comparator
#define ADS1015_COMP_LAT_ON     0x0004  // Latching comparator

// Comparator Queue (Bits 1-0)
#define ADS1015_COMP_QUE_1      0x0000  // Assert after one conversion
#define ADS1015_COMP_QUE_2      0x0001  // Assert after two conversions
#define ADS1015_COMP_QUE_4      0x0002  // Assert after four conversions
#define ADS1015_COMP_QUE_DIS    0x0003  // Disable comparator (default)

/* Status and Error Codes */
typedef enum {
    ADS1015_OK = 0,
    ADS1015_ERROR_I2C,
    ADS1015_ERROR_TIMEOUT,
    ADS1015_ERROR_PARAM,
    ADS1015_ERROR_NOT_READY
} ADS1015_Status;

/* Channel Selection */
typedef enum {
    ADS1015_CHANNEL_0 = 0,
    ADS1015_CHANNEL_1,
    ADS1015_CHANNEL_2,
    ADS1015_CHANNEL_3,
    ADS1015_DIFF_0_1,    // Differential channel 0-1
    ADS1015_DIFF_0_3,    // Differential channel 0-3
    ADS1015_DIFF_1_3,    // Differential channel 1-3
    ADS1015_DIFF_2_3     // Differential channel 2-3
} ADS1015_Channel;

/* Gain Settings */
typedef enum {
    ADS1015_GAIN_TWOTHIRDS = 0,  // +/-6.144V
    ADS1015_GAIN_ONE,             // +/-4.096V
    ADS1015_GAIN_TWO,             // +/-2.048V(default)
    ADS1015_GAIN_FOUR,            // +/-1.024V
    ADS1015_GAIN_EIGHT,           // +/-0.512V
    ADS1015_GAIN_SIXTEEN          // +/-0.256V
} ADS1015_Gain;

/* Data Rate Settings */
typedef enum {
    ADS1015_RATE_128SPS = 0,
    ADS1015_RATE_250SPS,
    ADS1015_RATE_490SPS,
    ADS1015_RATE_920SPS,
    ADS1015_RATE_1600SPS,
    ADS1015_RATE_2400SPS,
    ADS1015_RATE_3300SPS
} ADS1015_DataRate;

/* ADS1015 Handle Structure */
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t address;
    uint16_t config;
    ADS1015_Gain gain;
    ADS1015_DataRate data_rate;
    bool continuous_mode;
    uint32_t timeout_ms;
} ADS1015_HandleTypeDef;

extern ADS1015_HandleTypeDef hads1015;

/* Function Prototypes */

/* Initialization */
ADS1015_Status ADS1015_Init(ADS1015_HandleTypeDef *hads, I2C_HandleTypeDef *hi2c, uint8_t address);
ADS1015_Status ADS1015_Reset(ADS1015_HandleTypeDef *hads);

/* Configuration */
ADS1015_Status ADS1015_SetGain(ADS1015_HandleTypeDef *hads, ADS1015_Gain gain);
ADS1015_Status ADS1015_SetDataRate(ADS1015_HandleTypeDef *hads, ADS1015_DataRate rate);
ADS1015_Status ADS1015_SetMode(ADS1015_HandleTypeDef *hads, bool continuous);

/* Single-Ended Reading */
ADS1015_Status ADS1015_ReadChannel(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel, int16_t *value);
ADS1015_Status ADS1015_ReadVoltage(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel, float *voltage);

/* Differential Reading */
ADS1015_Status ADS1015_ReadDifferential_0_1(ADS1015_HandleTypeDef *hads, int16_t *value);
ADS1015_Status ADS1015_ReadDifferential_2_3(ADS1015_HandleTypeDef *hads, int16_t *value);
ADS1015_Status ADS1015_ReadDifferentialVoltage_0_1(ADS1015_HandleTypeDef *hads, float *voltage);
ADS1015_Status ADS1015_ReadDifferentialVoltage_2_3(ADS1015_HandleTypeDef *hads, float *voltage);

/* Continuous Mode */
ADS1015_Status ADS1015_StartContinuous(ADS1015_HandleTypeDef *hads, ADS1015_Channel channel);
ADS1015_Status ADS1015_StopContinuous(ADS1015_HandleTypeDef *hads);
ADS1015_Status ADS1015_GetLastConversion(ADS1015_HandleTypeDef *hads, int16_t *value);
bool ADS1015_IsConversionReady(ADS1015_HandleTypeDef *hads);

/* Low Level Functions */
ADS1015_Status ADS1015_WriteRegister(ADS1015_HandleTypeDef *hads, uint8_t reg, uint16_t value);
ADS1015_Status ADS1015_ReadRegister(ADS1015_HandleTypeDef *hads, uint8_t reg, uint16_t *value);
float ADS1015_ConvertToVoltage(ADS1015_HandleTypeDef *hads, int16_t raw_value);






/* Auto Zero Calibration Functions */
void ADS1015_AutoZeroCalibration(void);
void ADS1015_SetOffsetValues(float offset_ch01, float offset_ch23);
void ADS1015_GetCalibratedValues(float *calibrated_ch01, float *calibrated_ch23);
void ADS1015_ResetOffset(void);
void Read_ADS1015_Differential_WithOffset(void);






void ADS1015_QuickInit(void);
float ADS1015_QuickRead_CH01(void);
float ADS1015_QuickRead_CH23(void);
HAL_StatusTypeDef ADS1015_ReadBothChannels(float *ch01, float *ch23);
void Read_ADS1015_Differential(void);
void Start_ADS1015_Continuous(void);
void Read_ADS1015_Continuous(void);
void Read_All_SingleEnded_Channels(void);




/* 4 Channel Reading Functions */
HAL_StatusTypeDef ADS1015_ReadAllChannels(float *ch0, float *ch1, float *ch2, float *ch3);
void ADS1015_ReadAllChannels_WithOffset(void);
void ADS1015_AutoZeroCalibration_AllChannels(void);
void ADS1015_SetOffset_AllChannels(float offset_ch0, float offset_ch1, float offset_ch2, float offset_ch3);
float ADS1015_ApplyDeadzone(float value);
void ADS1015_SetDeadzone(float threshold, bool enable);







#ifdef __cplusplus
}
#endif

#endif /* __ADS1015_H */

