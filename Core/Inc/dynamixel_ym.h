/**
  ******************************************************************************
  * @file    dynamixel_ym.h
  * @brief   Dynamixel YM070/080 Protocol 2.0 Driver Header
  ******************************************************************************
*/

#ifndef __DYNAMIXEL_YM_H
#define __DYNAMIXEL_YM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f3xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "main.h"

/* Motor ID */
#define MOTOR1_ID    1
#define MOTOR2_ID    2

#define ON    1
#define OFF   0

/* Dynamixel Protocol 2.0 Header */
#define DXL_HEADER_SIZE         4
#define DXL_MIN_PACKET_SIZE     10

#define DXL_HEADER_1            0xFF
#define DXL_HEADER_2            0xFF
#define DXL_HEADER_3            0xFD
#define DXL_HEADER_4            0x00

/* Instruction */
#define DXL_INST_PING           0x01
#define DXL_INST_READ           0x02
#define DXL_INST_WRITE          0x03
#define DXL_INST_REG_WRITE      0x04
#define DXL_INST_ACTION         0x05
#define DXL_INST_FACTORY_RESET  0x06
#define DXL_INST_REBOOT         0x08
#define DXL_INST_CLEAR			0x10
#define DXL_INST_SYNC_READ      0x82
#define DXL_INST_SYNC_WRITE     0x83
#define DXL_INST_BULK_READ      0x92
#define DXL_INST_BULK_WRITE     0x93

/* Control Table Addresses for YM070/080 */
#define ADDR_MODEL_NUMBER       0
#define ADDR_MODEL_INFO         2
#define ADDR_FIRMWARE_VERSION   6
#define ADDR_ID                 7
#define ADDR_BAUD_RATE          8
#define ADDR_SECONDARY_ID       10
#define ADDR_RETURN_DELAY       13
#define ADDR_STATUS_RETURN_LEVEL 15
#define ADDR_DRIVE_MODE         32
#define ADDR_OPERATING_MODE     33
#define ADDR_PROTOCOL_TYPE      11
#define ADDR_HOMING_OFFSET      52
#define ADDR_MOVING_THRESHOLD   48
#define ADDR_TEMPERATURE_LIMIT  56
#define ADDR_MAX_VOLTAGE_LIMIT  60
#define ADDR_MIN_VOLTAGE_LIMIT  62
#define ADDR_PWM_LIMIT          64
#define ADDR_CURRENT_LIMIT      66
#define ADDR_ACCELERATION_LIMIT 68
#define ADDR_VELOCITY_LIMIT     72
#define ADDR_MAX_POSITION_LIMIT 76
#define ADDR_MIN_POSITION_LIMIT 84
#define ADDR_CONTROLLER_STATUS	152
#define ADDR_ERROR_CODE			153
#define ADDR_TORQUE_ENABLE      512
#define ADDR_LED                513
#define ADDR_VELOCITY_I_GAIN    212
#define ADDR_VELOCITY_P_GAIN    216
#define ADDR_POSITION_D_GAIN    224
#define ADDR_POSITION_I_GAIN    228
#define ADDR_POSITION_P_GAIN    232
#define ADDR_GOAL_PWM           524
#define ADDR_GOAL_CURRENT       526
#define ADDR_GOAL_VELOCITY      528
#define ADDR_PROFILE_ACCEL      240
#define ADDR_PROFILE_VELOCITY   244
#define ADDR_GOAL_POSITION      532
#define ADDR_REALTIME_TICK      542
#define ADDR_MOVING_STATUS      541
#define ADDR_PRESENT_PWM        544
#define ADDR_PRESENT_CURRENT    546
#define ADDR_PRESENT_VELOCITY   548
#define ADDR_PRESENT_POSITION   552
#define ADDR_POSITION_TRAJECTORY 560
#define ADDR_VELOCITY_TRAJECTORY 564
#define ADDR_PRESENT_INPUT_VOLT	568
#define ADDR_PRESENT_TEMP       570
#define ADDR_PRESENT_MOTOR_TEMP	571

/* Operating Mode */
#define OP_MODE_CURRENT         0
#define OP_MODE_VELOCITY        1
#define OP_MODE_POSITION        3
#define OP_MODE_EXT_POS         4
#define OP_MODE_CURRENT_POS     5
#define OP_MODE_PWM             16

/* Buffer Sizes */
#define DMA_RX_BUFFER_SIZE		120
#define DMA_TX_BUFFER_SIZE		30
#define DXL_MAX_PACKET_SIZE     120
#define TEMP_BUFFER_SIZE        120

#define DXL_TIMEOUT_MS          300

/* Scale factor */
#define SCALE_RETURN_DELAY_TIME         2 // us
#define SCALE_POSITION_LIMIT_THRESHOLD  1 // pulse
#define SCALE_IN_POSITION_THRESHOLD     1 // pulse
#define SCALE_FOLLOWING_ERROR_THRESHOLD 1 // pulse
#define SCALE_MOVING_THRESHOLD          5 // pulse
#define SCALE_HOMING_OFFSET             1 // pulse
#define SCALE_VOLTAGE_LIMIT             0.1f // V
#define SCALE_PWM_LIMIT                 0.1f // %
#define SCALE_CURRENT_LIMIT             0.01f // A
#define SCALE_POSITION_LIMIT            1 // pulse
#define SCALE_SAFE_STOP_TIME            1 // us
#define SCALE_BRAKE_DELAY               1 // ms
#define SCALE_GOAL_UPDATE_DELAY         1 // ms
#define SCALE_PROFILE_ACCELERATION      10 // rev/min^2
#define SCALE_PROFILE_VELOCITY          0.01f // rev/min
#define SCALE_PROFILE_ACCELERATION_TIME 0.2f // ms
#define SCALE_PROFILE_TIME              0.2f // ms
#define SCALE_PWM_OFFSET                0.1f // %
#define SCALE_CURRENT_OFFSET            0.01f // A
#define SCALE_VELOCITY_OFFSET           0.01f // rev/min
#define SCALE_GOAL_PWM                  0.1f // %
#define SCALE_GOAL_CURRENT              0.01f // A
#define SCALE_GOAL_VELOCITY             0.01f // rev/min
#define SCALE_GOAL_POSITION             1 // pulse
#define SCALE_PRESENT_PWM               0.1f // %
#define SCALE_PRESENT_CURRENT           0.01f // A
#define SCALE_PRESENT_VELOCITY          0.01f // rev/min
#define SCALE_PRESENT_POSITION          1 // pulse

/* Constants */
#define C_PULSE_TO_DEG                  0.006866f

/* Factors */
#define F_POSITION                      1 // pulse
#define F_PWM_LIM                       10.0f
#define F_CURRENT                       100.0f
#define F_ACCELERATION                  0.1f
#define F_VELOCITY		                100.0f
#define F_DEG_TO_PULSE					145.64f

/* Baudrate */
#define BAUDRATE_9600                   0
#define BAUDRATE_57600                  1
#define BAUDRATE_115200                 2
#define BAUDRATE_1M                     3
#define BAUDRATE_2M                     4
#define BAUDRATE_3M                     5
#define BAUDRATE_4M                     6
#define BAUDRATE_4_HALF_M               7
#define BAUDRATE_6M                     8
#define BAUDARATE_10_HALF_M             9

/* Controller state */
#define STATE_START                     0
#define STATE_INIT_SYSTEM               1
#define STATE_INVERTER_OFF              2
#define STATE_DYNAMIC_BRAKE             3
#define STATE_PROCESSING_TORQUE_ON      4
#define STATE_RUNNING                   5
#define STATE_PROCESSING_TORQUE_OFF     6
#define STATE_DETECTED_HW_FAULT         7
#define STATE_HW_FAULT                  8

/* Error code */
#define ERR_NO_ERROR                    0
#define ERR_OVER_VOLTAGE                0x01
#define ERR_LOW_VOLTAGE                 0x02
#define ERR_INVERTER_OVERHEATING        0x03
#define ERR_MOTOR_OVERHEATING           0x04
#define ERR_OVERLOAD                    0x05
#define ERR_INVERTER                    0x07
#define ERR_BATTERY_WARNING             0x09
#define ERR_BATTERY_ERROR               0x0A
#define ERR_MAGNET                      0x0B
#define ERR_MULTI_TURN                  0x0C
#define ERR_ENCODER                     0x0D
#define ERR_HALL_SENSOR                 0x0E
#define ERR_CALIBRATION                 0x0F
#define ERR_FOLLOWING                   0x11
#define ERR_BUS_WATCHDOG                0x12
#define ERR_OVER_SPEED                  0x13
#define ERR_POSITION_LIMIT_REACHED      0x14

#define ERR_CONNECTION_TIMEOUT			0x99

/* Status Resutn Level */
#define RETURN_TO_PING 					0x00
#define RETURN_TO_PING_AND_READ 		0x01
#define RETURN_TO_ALL 					0x02

/* Error Codes */
typedef enum {
    DXL_OK = 0,
	DXL_ERROR,
    DXL_ERROR_TIMEOUT,
    DXL_ERROR_CRC,
    DXL_ERROR_PARAM,
    DXL_ERROR_TX,
    DXL_ERROR_RX,
	DXL_ERROR_MULTITURN
} DXL_Status;
		

/* Dynamixel Handle Structure */
typedef struct {
    UART_HandleTypeDef *huart;
    GPIO_TypeDef *dir_gpio_port;
    uint16_t dir_gpio_pin;
    uint8_t tx_buffer[DMA_TX_BUFFER_SIZE];
    uint16_t rx_length;
    uint8_t rx_complete;
    uint32_t timeout_ms;
} DXL_HandleTypeDef;



extern DXL_HandleTypeDef hdxl;
extern uint8_t dma_rx_buffer[DMA_RX_BUFFER_SIZE];
extern uint8_t temp_rx_buffer[TEMP_BUFFER_SIZE];
extern volatile uint32_t temp_rx_head;      // 읽기 포인터
extern volatile uint32_t temp_rx_tail;      // 쓰기 포인터


/* Function Prototypes */

/* Initialization */
void DXL_Init(DXL_HandleTypeDef *hdxl, UART_HandleTypeDef *huart, GPIO_TypeDef *dir_port, uint16_t dir_pin);

/* Low Level Functions */
DXL_Status DXL_SendPacket(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t inst, uint8_t *params, uint16_t param_len);
DXL_Status DXL_ReceivePacket(DXL_HandleTypeDef *hdxl, uint8_t *id, uint8_t *error, uint8_t *params, uint16_t *param_len);
uint16_t DXL_CalculateCRC16(uint8_t *data, uint16_t length);

/* Basic Control Functions */
DXL_Status DXL_Ping(DXL_HandleTypeDef *hdxl, uint8_t id);
DXL_Status DXL_Clear_Multiturn(DXL_HandleTypeDef *hdxl, uint8_t id);
DXL_Status DXL_Clear_Error(DXL_HandleTypeDef *hdxl, uint8_t id);
DXL_Status DXL_Reboot(DXL_HandleTypeDef *hdxl, uint8_t id);

/* LED Control */
DXL_Status DXL_SetLED(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t state);

/* Torque Control */
DXL_Status DXL_SetTorqueEnable(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t enable);

/* Read Functions */
DXL_Status DXL_ReadByte(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint8_t *data);
DXL_Status DXL_ReadWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint16_t *data);
DXL_Status DXL_ReadDWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint32_t *data);

/* Write Functions */
DXL_Status DXL_WriteByte(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint8_t data);
DXL_Status DXL_WriteWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint16_t data);
DXL_Status DXL_WriteDWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint32_t data);

/* Motion Control Functions */
DXL_Status DXL_SetGoalPosition(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t position);
DXL_Status DXL_SetGoalVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t velocity);
DXL_Status DXL_SetGoalCurrent(DXL_HandleTypeDef *hdxl, uint8_t id, int16_t current);

void UNIST_SetGoalVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t velocity);
void UNIST_update(DXL_HandleTypeDef *hdxl);


DXL_Status DXL_SetProfileVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t velocity);
DXL_Status DXL_SetProfileAcceleration(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t acceleration);

/* Status Read Functions */
DXL_Status DXL_GetControllerStatus(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *Status);
DXL_Status DXL_GetPresentPosition(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t *position);
DXL_Status DXL_GetPresentVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t *velocity);
DXL_Status DXL_GetPresentCurrent(DXL_HandleTypeDef *hdxl, uint8_t id, int16_t *current);
DXL_Status DXL_GetPresentTemperature(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *temperature);
DXL_Status DXL_IsMoving(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *moving);
DXL_Status DXL_GetPresentInverterTemp(DXL_HandleTypeDef *hdxl, uint8_t id, int8_t *inverter_temp);
DXL_Status DXL_GetPresentMotorTemp(DXL_HandleTypeDef *hdxl, uint8_t id, int8_t *motor_temp);


/* Operating Mode */
DXL_Status DXL_SetOperatingMode(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t mode);

/* DMA Callbacks */
void PrintMotorStatusWithCurrent(uint8_t motor_id);
void Motor_Mode_Setting(void);
void PositionModeExample(void);
void PrintMenu(void);
void VelocityModeExample(void);
void transfer_dma_to_temp_buffer(void);

/* UNIST control parameter */
extern double mbar[2];
extern double forget[2];
extern double q[2];
extern double q_dot[2];
extern double q_ddot[2];
extern double prev_q[2];
extern double prev_q_dot[2];
extern double torque[2];
extern double desired_q[2];
extern double desired_q_dot[2];
extern double desired_q_ddot[2];

extern const double dt; //1000Hz
extern const double torque2amp;
extern uint8_t G_Controller_Status;


	


#ifdef __cplusplus
}
#endif

#endif /* __DYNAMIXEL_YM_H */

