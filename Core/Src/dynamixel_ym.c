/**
  ******************************************************************************
  * @file    dynamixel_ym.c
  * @brief   Dynamixel YM070/080 Protocol 2.0 Driver Implementation (Improved)
  ******************************************************************************
  */

#include "dynamixel_ym.h"
#include <string.h>

/* Private macros */
#define SET_TX_MODE(hdxl)   HAL_GPIO_WritePin(hdxl->dir_gpio_port, hdxl->dir_gpio_pin, GPIO_PIN_SET)
#define SET_RX_MODE(hdxl)   HAL_GPIO_WritePin(hdxl->dir_gpio_port, hdxl->dir_gpio_pin, GPIO_PIN_RESET)

/* CRC Table for Protocol 2.0 */
static const uint16_t crc_table[256] = {
    0x0000, 0x8005, 0x800F, 0x000A, 0x801B, 0x001E, 0x0014, 0x8011,
    0x8033, 0x0036, 0x003C, 0x8039, 0x0028, 0x802D, 0x8027, 0x0022,
    0x8063, 0x0066, 0x006C, 0x8069, 0x0078, 0x807D, 0x8077, 0x0072,
    0x0050, 0x8055, 0x805F, 0x005A, 0x804B, 0x004E, 0x0044, 0x8041,
    0x80C3, 0x00C6, 0x00CC, 0x80C9, 0x00D8, 0x80DD, 0x80D7, 0x00D2,
    0x00F0, 0x80F5, 0x80FF, 0x00FA, 0x80EB, 0x00EE, 0x00E4, 0x80E1,
    0x00A0, 0x80A5, 0x80AF, 0x00AA, 0x80BB, 0x00BE, 0x00B4, 0x80B1,
    0x8093, 0x0096, 0x009C, 0x8099, 0x0088, 0x808D, 0x8087, 0x0082,
    0x8183, 0x0186, 0x018C, 0x8189, 0x0198, 0x819D, 0x8197, 0x0192,
    0x01B0, 0x81B5, 0x81BF, 0x01BA, 0x81AB, 0x01AE, 0x01A4, 0x81A1,
    0x01E0, 0x81E5, 0x81EF, 0x01EA, 0x81FB, 0x01FE, 0x01F4, 0x81F1,
    0x81D3, 0x01D6, 0x01DC, 0x81D9, 0x01C8, 0x81CD, 0x81C7, 0x01C2,
    0x0140, 0x8145, 0x814F, 0x014A, 0x815B, 0x015E, 0x0154, 0x8151,
    0x8173, 0x0176, 0x017C, 0x8179, 0x0168, 0x816D, 0x8167, 0x0162,
    0x8123, 0x0126, 0x012C, 0x8129, 0x0138, 0x813D, 0x8137, 0x0132,
    0x0110, 0x8115, 0x811F, 0x011A, 0x810B, 0x010E, 0x0104, 0x8101,
    0x8303, 0x0306, 0x030C, 0x8309, 0x0318, 0x831D, 0x8317, 0x0312,
    0x0330, 0x8335, 0x833F, 0x033A, 0x832B, 0x032E, 0x0324, 0x8321,
    0x0360, 0x8365, 0x836F, 0x036A, 0x837B, 0x037E, 0x0374, 0x8371,
    0x8353, 0x0356, 0x035C, 0x8359, 0x0348, 0x834D, 0x8347, 0x0342,
    0x03C0, 0x83C5, 0x83CF, 0x03CA, 0x83DB, 0x03DE, 0x03D4, 0x83D1,
    0x83F3, 0x03F6, 0x03FC, 0x83F9, 0x03E8, 0x83ED, 0x83E7, 0x03E2,
    0x83A3, 0x03A6, 0x03AC, 0x83A9, 0x03B8, 0x83BD, 0x83B7, 0x03B2,
    0x0390, 0x8395, 0x839F, 0x039A, 0x838B, 0x038E, 0x0384, 0x8381,
    0x0280, 0x8285, 0x828F, 0x028A, 0x829B, 0x029E, 0x0294, 0x8291,
    0x82B3, 0x02B6, 0x02BC, 0x82B9, 0x02A8, 0x82AD, 0x82A7, 0x02A2,
    0x82E3, 0x02E6, 0x02EC, 0x82E9, 0x02F8, 0x82FD, 0x82F7, 0x02F2,
    0x02D0, 0x82D5, 0x82DF, 0x02DA, 0x82CB, 0x02CE, 0x02C4, 0x82C1,
    0x8243, 0x0246, 0x024C, 0x8249, 0x0258, 0x825D, 0x8257, 0x0252,
    0x0270, 0x8275, 0x827F, 0x027A, 0x826B, 0x026E, 0x0264, 0x8261,
    0x0220, 0x8225, 0x822F, 0x022A, 0x823B, 0x023E, 0x0234, 0x8231,
    0x8213, 0x0216, 0x021C, 0x8219, 0x0208, 0x820D, 0x8207, 0x0202
};

//###########################################################################
// DMA 버퍼 및 링버퍼 관련 변수
//###########################################################################
extern UART_HandleTypeDef huart1;  // printf 출력용

// DMA 버퍼
uint8_t dma_rx_buffer[DMA_RX_BUFFER_SIZE];
uint8_t dma_tx_buffer[DMA_TX_BUFFER_SIZE];
volatile uint16_t rxidle_length = 0;
volatile uint8_t rxidle_ready = 0;


// DMA 수신 관련 변수
volatile uint16_t dma_rx_head = 0;
volatile uint16_t dma_rx_tail = 0;
volatile uint8_t dma_rx_flag = 0;

// 임시 처리용 링버퍼
volatile uint32_t temp_rx_head = 0;      // 읽기 포인터
volatile uint32_t temp_rx_tail = 0;      // 쓰기 포인터
uint8_t temp_rx_buffer[TEMP_BUFFER_SIZE] = {0};

// Dynamixel 패킷 구조체
typedef struct {
    uint8_t id;
    uint16_t length;
    uint8_t instruction;
    uint8_t params[200];
    uint16_t param_length;
    uint16_t crc;
    uint8_t valid;
} dynamixel_packet_t;




//========================================================
//		다중 모터 관리 (256개)
//========================================================
#define MAX_MOTOR_COUNT	3

typedef struct {
    uint8_t id;                    // 모터 ID
    char name[16];                 // 모터 이름
    bool connected;                // 연결 상태
    bool torque_enabled;           // 토크 활성화 상태
    uint8_t operating_mode;        // 동작 모드
    
    // 현재 상태
    int32_t present_position;
    int32_t present_velocity;
    int16_t present_current;
    uint8_t present_temperature;
    
    // 목표값
    int32_t goal_position;
    int32_t goal_velocity;
    
    // 에러 정보
    uint8_t last_error;
    uint32_t error_count;
    uint32_t last_comm_time;
} DXL_Motor_t;

typedef struct {
    DXL_HandleTypeDef *hdxl;
    DXL_Motor_t motors[MAX_MOTOR_COUNT];
    uint8_t motor_count;
    bool sync_write_enabled;
    uint32_t last_sync_time;
} DXL_MultiMotor_t;

static DXL_MultiMotor_t multi_motor = {0};

/**
 * @brief 다중 모터 시스템 초기화
 */
DXL_Status DXL_MultiMotor_Init(DXL_HandleTypeDef *hdxl) {
    multi_motor.hdxl = hdxl;
    multi_motor.motor_count = 0;
    multi_motor.sync_write_enabled = true;
    
    printf(" Scanning for Dynamixel motors...\r\n");
    
    // 1~8 ID 범위에서 모터 스캔
    for (uint8_t id = 1; id <= 8; id++) {
        if (DXL_Ping(hdxl, id) == DXL_OK) {
            if (multi_motor.motor_count < MAX_MOTOR_COUNT) {
                DXL_Motor_t *motor = &multi_motor.motors[multi_motor.motor_count];
                
                motor->id = id;
                snprintf(motor->name, sizeof(motor->name), "Motor_%d", id);
                motor->connected = true;
                motor->last_comm_time = HAL_GetTick();
                
                // 기본 정보 읽기
                DXL_ReadByte(hdxl, id, ADDR_OPERATING_MODE, &motor->operating_mode);
                
                multi_motor.motor_count++;
                printf(" Found Motor ID: %d\r\n", id);
            }
        }
        HAL_Delay(10);  // 스캔 간격
    }
    
    printf(" Total motors found: %d\r\n", multi_motor.motor_count);
    return multi_motor.motor_count > 0 ? DXL_OK : DXL_ERROR;
}

/**
 * @brief 특정 모터들만 등록
 */
DXL_Status DXL_MultiMotor_Register(DXL_HandleTypeDef *hdxl, uint8_t *motor_ids, uint8_t count, const char **names) {
    multi_motor.hdxl = hdxl;
    multi_motor.motor_count = 0;
    
    for (uint8_t i = 0; i < count && i < MAX_MOTOR_COUNT; i++) {
        if (DXL_Ping(hdxl, motor_ids[i]) == DXL_OK) {
            DXL_Motor_t *motor = &multi_motor.motors[multi_motor.motor_count];
            
            motor->id = motor_ids[i];
            if (names && names[i]) {
                strncpy(motor->name, names[i], sizeof(motor->name) - 1);
            } else {
                snprintf(motor->name, sizeof(motor->name), "Motor_%d", motor_ids[i]);
            }
            motor->connected = true;
            
            multi_motor.motor_count++;
            printf(" Registered %s (ID: %d)\r\n", motor->name, motor->id);
        }
    }
    
    return multi_motor.motor_count > 0 ? DXL_OK : DXL_ERROR;
}

/**
 * @brief ID로 모터 찾기
 */
DXL_Motor_t* DXL_FindMotor(uint8_t id) {
    for (uint8_t i = 0; i < multi_motor.motor_count; i++) {
        if (multi_motor.motors[i].id == id) {
            return &multi_motor.motors[i];
        }
    }
    return NULL;
}


/**
 * @brief 개별 모터 토크 제어
 */
DXL_Status DXL_MultiMotor_SetTorque(uint8_t id, bool enable) {
    DXL_Motor_t *motor = DXL_FindMotor(id);
    if (!motor) return DXL_ERROR_PARAM;
    
    DXL_Status status = DXL_SetTorqueEnable(multi_motor.hdxl, id, enable ? 1 : 0);
    if (status == DXL_OK) {
        motor->torque_enabled = enable;
        printf(" %s torque %s\r\n", motor->name, enable ? "ON" : "OFF");
    }
    return status;
}

/**
 * @brief 개별 모터 위치 제어
 */
DXL_Status DXL_MultiMotor_SetPosition(uint8_t id, int32_t position) {
    DXL_Motor_t *motor = DXL_FindMotor(id);
    if (!motor) return DXL_ERROR_PARAM;
    
    DXL_Status status = DXL_SetGoalPosition(multi_motor.hdxl, id, position);
    if (status == DXL_OK) {
        motor->goal_position = position;
    }
    return status;
}

/**
 * @brief 개별 모터 속도 제어
 */
DXL_Status DXL_MultiMotor_SetVelocity(uint8_t id, int32_t velocity) {
    DXL_Motor_t *motor = DXL_FindMotor(id);
    if (!motor) return DXL_ERROR_PARAM;
    
    DXL_Status status = DXL_SetGoalVelocity(multi_motor.hdxl, id, velocity);
    if (status == DXL_OK) {
        motor->goal_velocity = velocity;
    }
    return status;
}

/**
 * @brief Sync Write 패킷 전송
 */
DXL_Status DXL_SyncWrite(DXL_HandleTypeDef *hdxl, uint16_t address, uint16_t data_length, 
                        uint8_t *motor_ids, uint8_t **data_list, uint8_t motor_count) {
    if (motor_count == 0 || motor_count > MAX_MOTOR_COUNT) return DXL_ERROR_PARAM;
    
    uint16_t packet_len = 4 + (data_length + 1) * motor_count + 3; // Header + data + CRC
    uint16_t total_len = packet_len + 7;
    uint16_t idx = 0;
    
    if (total_len > DXL_MAX_PACKET_SIZE) return DXL_ERROR_PARAM;
    
    // 패킷 헤더
    hdxl->tx_buffer[idx++] = DXL_HEADER_1;
    hdxl->tx_buffer[idx++] = DXL_HEADER_2;
    hdxl->tx_buffer[idx++] = DXL_HEADER_3;
    hdxl->tx_buffer[idx++] = DXL_HEADER_4;
    
    // Broadcast ID
    hdxl->tx_buffer[idx++] = 0xFE;
    
    // Packet length
    hdxl->tx_buffer[idx++] = (uint8_t)(packet_len & 0xFF);
    hdxl->tx_buffer[idx++] = (uint8_t)((packet_len >> 8) & 0xFF);
    
    // Sync Write Instruction
    hdxl->tx_buffer[idx++] = DXL_INST_SYNC_WRITE;
    
    // Address
    hdxl->tx_buffer[idx++] = (uint8_t)(address & 0xFF);
    hdxl->tx_buffer[idx++] = (uint8_t)((address >> 8) & 0xFF);
    
    // Data length per motor
    hdxl->tx_buffer[idx++] = (uint8_t)(data_length & 0xFF);
    hdxl->tx_buffer[idx++] = (uint8_t)((data_length >> 8) & 0xFF);
    
    // Motor data
    for (uint8_t i = 0; i < motor_count; i++) {
        hdxl->tx_buffer[idx++] = motor_ids[i];  // Motor ID
        for (uint16_t j = 0; j < data_length; j++) {
            hdxl->tx_buffer[idx++] = data_list[i][j];  // Data
        }
    }
    
    // CRC 계산 및 추가
    uint16_t crc = DXL_CalculateCRC16(hdxl->tx_buffer, idx);
    hdxl->tx_buffer[idx++] = (uint8_t)(crc & 0xFF);
    hdxl->tx_buffer[idx++] = (uint8_t)((crc >> 8) & 0xFF);
    
    // 전송
    return DXL_SendRawPacket(hdxl, hdxl->tx_buffer, idx);
}

/**
 * @brief 모든 모터 동시 위치 제어
 */
DXL_Status DXL_MultiMotor_SyncSetPosition(int32_t *positions, uint8_t motor_count) {
    if (motor_count > multi_motor.motor_count) motor_count = multi_motor.motor_count;
    
    uint8_t motor_ids[MAX_MOTOR_COUNT];
    uint8_t *data_list[MAX_MOTOR_COUNT];
    uint8_t data_buffers[MAX_MOTOR_COUNT][4];  // 4 bytes per position
    
    // 데이터 준비
    for (uint8_t i = 0; i < motor_count; i++) {
        motor_ids[i] = multi_motor.motors[i].id;
        data_list[i] = data_buffers[i];
        
        // Little Endian으로 위치 데이터 변환
        data_buffers[i][0] = (uint8_t)(positions[i] & 0xFF);
        data_buffers[i][1] = (uint8_t)((positions[i] >> 8) & 0xFF);
        data_buffers[i][2] = (uint8_t)((positions[i] >> 16) & 0xFF);
        data_buffers[i][3] = (uint8_t)((positions[i] >> 24) & 0xFF);
        
        multi_motor.motors[i].goal_position = positions[i];
    }
    
    DXL_Status status = DXL_SyncWrite(multi_motor.hdxl, ADDR_GOAL_POSITION, 4, 
                                     motor_ids, data_list, motor_count);
    
    if (status == DXL_OK) {
        multi_motor.last_sync_time = HAL_GetTick();
        printf(" Sync position set for %d motors\r\n", motor_count);
    }
    
    return status;
}

/**
 * @brief 모든 모터 동시 속도 제어
 */
DXL_Status DXL_MultiMotor_SyncSetVelocity(int32_t *velocities, uint8_t motor_count) {
    if (motor_count > multi_motor.motor_count) motor_count = multi_motor.motor_count;
    
    uint8_t motor_ids[MAX_MOTOR_COUNT];
    uint8_t *data_list[MAX_MOTOR_COUNT];
    uint8_t data_buffers[MAX_MOTOR_COUNT][4];
    
    for (uint8_t i = 0; i < motor_count; i++) {
        motor_ids[i] = multi_motor.motors[i].id;
        data_list[i] = data_buffers[i];
        
        data_buffers[i][0] = (uint8_t)(velocities[i] & 0xFF);
        data_buffers[i][1] = (uint8_t)((velocities[i] >> 8) & 0xFF);
        data_buffers[i][2] = (uint8_t)((velocities[i] >> 16) & 0xFF);
        data_buffers[i][3] = (uint8_t)((velocities[i] >> 24) & 0xFF);
        
        multi_motor.motors[i].goal_velocity = velocities[i];
    }
    
    return DXL_SyncWrite(multi_motor.hdxl, ADDR_GOAL_VELOCITY, 4, 
                        motor_ids, data_list, motor_count);
}

/**
 * @brief 모든 모터 상태 업데이트 (순차 읽기)
 */
DXL_Status DXL_MultiMotor_UpdateAllStatus(void) {
    uint32_t start_time = HAL_GetTick();
    uint8_t success_count = 0;
    
    for (uint8_t i = 0; i < multi_motor.motor_count; i++) {
        DXL_Motor_t *motor = &multi_motor.motors[i];
        
        // 위치 읽기
        if (DXL_GetPresentPosition(multi_motor.hdxl, motor->id, &motor->present_position) == DXL_OK) {
            success_count++;
        }
        
        // 속도 읽기 (매번 읽지 않고 번갈아 읽기)
        if (i % 2 == (HAL_GetTick() % 2)) {
            DXL_GetPresentVelocity(multi_motor.hdxl, motor->id, &motor->present_velocity);
        }
        
        // 전류 읽기 (더 적게 읽기)
        if (i % 4 == (HAL_GetTick() % 4)) {
            DXL_GetPresentCurrent(multi_motor.hdxl, motor->id, &motor->present_current);
        }
        
        motor->last_comm_time = HAL_GetTick();
    }
    
    uint32_t read_time = HAL_GetTick() - start_time;
    printf(" Status update: %d/%d motors, %lu ms\r\n", 
           success_count, multi_motor.motor_count, read_time);
    
    return success_count > 0 ? DXL_OK : DXL_ERROR;
}

/**
 * @brief 특정 모터들만 빠르게 위치 읽기
 */
DXL_Status DXL_MultiMotor_ReadPositions(uint8_t *motor_indices, uint8_t count, int32_t *positions) {
    for (uint8_t i = 0; i < count; i++) {
        if (motor_indices[i] >= multi_motor.motor_count) continue;
        
        DXL_Motor_t *motor = &multi_motor.motors[motor_indices[i]];
        if (DXL_GetPresentPosition(multi_motor.hdxl, motor->id, &positions[i]) == DXL_OK) {
            motor->present_position = positions[i];
        }
    }
    return DXL_OK;
}


//========================================================
//		다중 모터 관리 END
//========================================================


















/**
// Dynamixel handler
 */
void DXL_Init(DXL_HandleTypeDef *hdxl, UART_HandleTypeDef *huart, GPIO_TypeDef *dir_port, uint16_t dir_pin)
{
	hdxl->huart = huart;
	hdxl->dir_gpio_port = dir_port;
	hdxl->dir_gpio_pin = dir_pin;
	hdxl->timeout_ms = DXL_TIMEOUT_MS;
	hdxl->rx_complete = 0;
	hdxl->rx_length = 0;

	// Set to RX mode by default
	SET_RX_MODE(hdxl);

	//HAL_UART_Receive_DMA(huart, dma_rx_buffer, DMA_RX_BUFFER_SIZE); // 링버퍼  모두 찰 때까지 계속 수신 
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_rx_buffer, sizeof(dma_rx_buffer));	//UART 라인이 IDLE 상태가 되면 (패킷 전송 완료) 즉시 수신 완료
	__HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);	// Half-Transfer IRQ 끔 (불필요)
}


/**
 * @brief Calculate CRC16 for Protocol 2.0
 */
uint16_t DXL_CalculateCRC16(uint8_t *data, uint16_t length)
{
    uint16_t crc_accum = 0;
    uint16_t i;
    uint16_t j;
    
    for(j = 0; j < length; j++)
    {
        i = ((uint16_t)(crc_accum >> 8) ^ data[j]) & 0xFF;
        crc_accum = (crc_accum << 8) ^ crc_table[i];
    }
    
    return crc_accum;
}

//###########################################################################
// 링버퍼 함수 
// DMA 버퍼에서 임시 버퍼로 데이터 전송
//###########################################################################

void transfer_dma_to_temp_buffer(void)
{
    __disable_irq();
    
    // 현재 DMA write 위치 계산
    uint32_t dma_write_pos = DMA_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    
    // 읽을 데이터가 있는지 확인
    uint32_t bytes_available = 0;
    if (dma_write_pos >= dma_rx_head) {
        bytes_available = dma_write_pos - dma_rx_head;
    } 
	else {
        bytes_available = (DMA_RX_BUFFER_SIZE - dma_rx_head) + dma_write_pos;
    }
    
    __enable_irq();
    
    // 새로운 데이터를 임시 버퍼로 복사
    for (uint32_t i = 0; i < bytes_available; i++) {
        uint32_t temp_tail = temp_rx_tail;
        
        // 임시 버퍼 오버플로우 방지
        uint32_t next_temp_tail = (temp_tail + 1) % TEMP_BUFFER_SIZE;
        if (next_temp_tail == temp_rx_head) {
            temp_rx_head = (temp_rx_head + 1) % TEMP_BUFFER_SIZE;
        }
        
        // 데이터 복사
        temp_rx_buffer[temp_tail] = dma_rx_buffer[dma_rx_head];
        temp_rx_tail = next_temp_tail;
        
        // DMA 읽기 포인터 업데이트
        dma_rx_head = (dma_rx_head + 1) % DMA_RX_BUFFER_SIZE;
    }
}



/**
 * @brief 임시 버퍼에서 사용 가능한 데이터 길이 계산
 */
uint32_t get_temp_buffer_available_length(void)
{
		uint32_t head = temp_rx_head;
		uint32_t tail = temp_rx_tail;
		
    if (tail >= head) {
        return tail - head;
    } 
	else {
        return TEMP_BUFFER_SIZE - head + tail;
    }

}

/**
 * @brief 임시 버퍼에서 1바이트 읽기
 */
uint8_t read_byte_from_temp_buffer(void)
{
    // volatile 변수를 지역 변수에 복사
    uint32_t local_head = temp_rx_head;
    
    if (get_temp_buffer_available_length() == 0) {
        return 0; // 데이터 없음
    }
    
    uint8_t data = temp_rx_buffer[local_head];
    temp_rx_head = (local_head + 1) % TEMP_BUFFER_SIZE;
    return data;
}

/**
 * @brief 임시 버퍼에서 여러 바이트 읽기 
 */
uint8_t peek_bytes_from_temp_buffer(uint8_t *dest, uint32_t length, uint32_t offset)
{
    if (get_temp_buffer_available_length() < (length + offset)) {
        return 0; // 데이터 부족
    }
    
    // volatile 변수를 지역 변수에 복사
    uint32_t local_head = temp_rx_head;
    uint32_t read_pos = (local_head + offset) % TEMP_BUFFER_SIZE;
    
    for (uint32_t i = 0; i < length; i++) {
        dest[i] = temp_rx_buffer[read_pos];
        read_pos = (read_pos + 1) % TEMP_BUFFER_SIZE;
    }
    
    return 1; // 성공
}

/**
 * @brief 임시 버퍼에서 데이터 스킵
 */
void skip_bytes_from_temp_buffer(uint32_t length)
{
    if (get_temp_buffer_available_length() >= length) {
        // volatile 변수를 지역 변수에 복사
        uint32_t local_head = temp_rx_head;
        temp_rx_head = (local_head + length) % TEMP_BUFFER_SIZE;
    }
}

/**
 * @brief Dynamixel 패킷 헤더 찾기
 */
uint8_t find_dynamixel_header(void)
{
    uint8_t header_pattern[4] = {DXL_HEADER_1, DXL_HEADER_2, DXL_HEADER_3, DXL_HEADER_4};
    uint8_t buffer[4];
    
    while (get_temp_buffer_available_length() >= 4) {
        if (peek_bytes_from_temp_buffer(buffer, 4, 0)) {
            if (memcmp(buffer, header_pattern, 4) == 0) {
                return 1; // 헤더 찾음
            }
        }
        // 헤더가 아니면 1바이트씩 이동
        read_byte_from_temp_buffer();
    }
    
    return 0; // 헤더 없음
}

/**
 * @brief  Dynamixel 패킷 파싱
 */
uint8_t parse_dynamixel_packet(dynamixel_packet_t *packet)
{
    uint8_t temp_buffer[DXL_MAX_PACKET_SIZE];
    uint16_t total_packet_size;
    uint16_t calculated_crc;
    uint16_t received_crc;
    
   
    // 헤더 찾기
    if (!find_dynamixel_header()) {
        return 0; // 헤더 없음
    }
    
#if 1 //[[ YI-YOO_ 2025.09.29_BEGIN -- // 최소 패킷 사이즈만큼 데이터가 있는지 확인
	uint8_t wait_count = 0;
	while (get_temp_buffer_available_length() < DXL_MIN_PACKET_SIZE) {
		HAL_Delay(2);
		wait_count++;
		if (wait_count > 50) {
			return 0;  // 타임아웃
		}
	}
#else
    uint32_t available = get_temp_buffer_available_length();
    if (available < DXL_MIN_PACKET_SIZE) {
        return 0; // 데이터 부족
    }
#endif //]] YI-YOO_ 2025.09.29_END -- // 최소 패킷 사이즈만큼 데이터가 있는지 확인

    
    // ID와 Length 읽기 (헤더 4바이트 + ID 1바이트 + Length 2바이트)
    if (!peek_bytes_from_temp_buffer(temp_buffer, 7, 0)) {
        return 0;
    }
	
    packet->id = temp_buffer[4];
    packet->length = temp_buffer[5] | ((uint16_t)temp_buffer[6] << 8); // Little Endian
	
    // 패킷 길이 검증
    if (packet->length < 3 || packet->length > (DXL_MAX_PACKET_SIZE - 7)) {
        // 잘못된 패킷, 헤더를 스킵하고 다시 찾기
        skip_bytes_from_temp_buffer(1);
        return 0;
    }
    
    total_packet_size = packet->length + 7; // Header(4) + ID(1) + Length(2) + Data + CRC(2)
    //printf("[DBG] Total packet size: %d\r\n", total_packet_size);		


#if 1    // 전체 패킷이 수신되었는지 확인
    wait_count = 0;
    while (get_temp_buffer_available_length() < total_packet_size) {
        HAL_Delay(1);
        wait_count++;
        if (wait_count > 50) {
            return 0;  // 타임아웃
        }
    }
#else	
    if (get_temp_buffer_available_length() < total_packet_size) {
        return 0; // 아직 패킷이 완전하지 않음
    }
#endif
    // 전체 패킷 읽기
    if (!peek_bytes_from_temp_buffer(temp_buffer, total_packet_size, 0)) {
        return 0;
    }
		
    // Instruction 추출
    packet->instruction = temp_buffer[7];
    
    // Status packet인 경우 (0x55)
    if (packet->instruction == 0x55) {
        // Error byte 처리
        if (packet->length >= 4) {  // Inst(1) + Error(1) + CRC(2)
            uint8_t error = temp_buffer[8];
            packet->param_length = packet->length - 4; // Length - Inst(1) - Error(1) - CRC(2)
            
            // Error를 params의 첫 바이트에 저장
            packet->params[0] = error;
            
            // 나머지 parameters 복사 (있는 경우)
            if (packet->param_length > 0) {
                memcpy(&packet->params[1], &temp_buffer[9], packet->param_length);
                packet->param_length++; // Error byte 포함
            } else {
                packet->param_length = 1; // Error byte만
            }
        }
    } 
		else
		{
        // 일반 패킷의 경우
        packet->param_length = packet->length - 3;
        if (packet->param_length > 0) {
            memcpy(packet->params, &temp_buffer[8], packet->param_length);
        }
    }
    
    // CRC 추출 (Little Endian으로 저장됨)
    received_crc = temp_buffer[total_packet_size - 2] | ((uint16_t)temp_buffer[total_packet_size - 1] << 8);
    
    // CRC 검증 (헤더부터 Parameters까지)
    calculated_crc = DXL_CalculateCRC16(temp_buffer, total_packet_size - 2);
    
    if (calculated_crc == received_crc) 
		{
        packet->crc = received_crc;
        packet->valid = 1;
        
        // 버퍼에서 패킷 제거
        skip_bytes_from_temp_buffer(total_packet_size);
        
        return 1; // 성공
    } 
		else 
		{
        // CRC 오류, 헤더를 스킵하고 다시 찾기
        skip_bytes_from_temp_buffer(1);
        packet->valid = 0;
//        printf("CRC Error: calc=0x%04X, recv=0x%04X\r\n", calculated_crc, received_crc);
        return 0;
    }
}

//###########################################################################
//  Print control menu
//###########################################################################
void PrintMenu(void)
{
    printf("\r\n");
    printf("=====================================\r\n");
    printf("         ADS1256 + Motor Control     \r\n");
    printf("=====================================\r\n");
    printf("Motor Commands:\r\n");
    printf("  1 - Position Mode Demo\r\n");
    printf("  2 - Velocity Mode Demo\r\n");
    printf("  3 - LED ON\r\n");
    printf("  4 - LED OFF\r\n");
    printf("  5 - Motor Status\r\n");
    printf("  6 - Torque Enable\r\n");
    printf("  7 - Torque Disable\r\n");
    printf("  8 - Custom Velocity Mode\r\n");
    printf("  + - Increase Velocity\r\n");
    printf("  - - Decrease Velocity\r\n");
    printf("  s - Stop Motor\r\n");
    printf("  p - Ping Test\r\n");
    printf("  l - LED Blink Test\r\n");
    printf("  v - Velocity Mode Setting\r\n");
    printf("\r\n");
    printf("ADS1256 Commands:\r\n");
    printf("  c - Start Continuous Dual Channel Read\r\n");
    printf("  x - Stop Continuous Reading\r\n");
    printf("  i - Show Reading Stats\r\n");
    printf("  f - Fast Dual Channel Read (Single)\r\n");
    printf("  m - Multi-Sample Fast Read (10 samples)\r\n");
    printf("\r\n");
    printf("Realtime Control Commands:\r\n");
    printf("  r - Toggle Realtime Control ON/OFF\r\n");
    printf("  d - Display Realtime Status\r\n");
    printf("  z - Zero Calibration Info\r\n");
    printf("  t - Velocity Scale Test\r\n");
    printf("\r\n");
    printf("ADS1256 Commands:\r\n");
    printf("  0 - Show this menu\r\n");
    printf("=====================================\r\n");
    printf("Enter command: ");
}


/**
 * @brief Send packet to Dynamixel
 */
DXL_Status DXL_SendPacket(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t inst, uint8_t *params, uint16_t param_len)
{
    uint16_t packet_len = param_len + 3; // instruction(1) + CRC(2)
    uint16_t total_len = packet_len + 7; // Header(4) + ID(1) + Length(2)
    uint16_t crc;
    uint16_t idx = 0;
    HAL_StatusTypeDef hal_status;
    
    if(total_len > DXL_MAX_PACKET_SIZE)
        return DXL_ERROR_PARAM;
    
    // Build packet header
    hdxl->tx_buffer[idx++] = DXL_HEADER_1;
    hdxl->tx_buffer[idx++] = DXL_HEADER_2;
    hdxl->tx_buffer[idx++] = DXL_HEADER_3;
    hdxl->tx_buffer[idx++] = DXL_HEADER_4;
    
    // ID
    hdxl->tx_buffer[idx++] = id;
    
    // Packet length (Low, High) - Little Endian
    hdxl->tx_buffer[idx++] = (uint8_t)(packet_len & 0xFF);
    hdxl->tx_buffer[idx++] = (uint8_t)((packet_len >> 8) & 0xFF);
    
    // Instruction
    hdxl->tx_buffer[idx++] = inst;
    
    // Parameters
    if(params != NULL && param_len > 0)
    {
        memcpy(&hdxl->tx_buffer[idx], params, param_len);
        idx += param_len;
    }
    
    // Calculate CRC
    crc = DXL_CalculateCRC16(hdxl->tx_buffer, idx);
    hdxl->tx_buffer[idx++] = (uint8_t)(crc & 0xFF);        // CRC Low
    hdxl->tx_buffer[idx++] = (uint8_t)((crc >> 8) & 0xFF); // CRC High
    
    // Set to TX mode
    SET_TX_MODE(hdxl);
    
    // Send packet via DMA
    hal_status = HAL_UART_Transmit_DMA(hdxl->huart, hdxl->tx_buffer, idx);
    
    if(hal_status != HAL_OK)
    {
        SET_RX_MODE(hdxl);
        return DXL_ERROR_TX;
    }
    
    // Wait for transmission complete
    uint32_t tickstart = HAL_GetTick();
    while(__HAL_UART_GET_FLAG(hdxl->huart, UART_FLAG_TC) == RESET)
    {
        if((HAL_GetTick() - tickstart) > hdxl->timeout_ms)
        {
            SET_RX_MODE(hdxl);
            return DXL_ERROR_TIMEOUT;
        }
    }
    
    // Switch back to RX mode
    SET_RX_MODE(hdxl);
    
    return DXL_OK;
}

/**
 * @brief Receive packet from Dynamixel (기존 방식 - 동기식)
 */
DXL_Status DXL_ReceivePacket(DXL_HandleTypeDef *hdxl, uint8_t *id, uint8_t *error, uint8_t *params, uint16_t *param_len)
{
    uint32_t tickstart = HAL_GetTick();
    dynamixel_packet_t packet;
    
    // Idle 콜백 대기 대신 버퍼에 데이터가 있는지 확인
    // Idle 콜백이 비동기적으로 언제든 올 수 있으므로
    uint32_t last_available = 0;
    uint32_t stable_count = 0;
    
    while ((HAL_GetTick() - tickstart) < hdxl->timeout_ms)
    {
        uint32_t current_available = get_temp_buffer_available_length();
        
        //  버퍼에 데이터가 있고 안정화되었는지 확인
        if (current_available > 0) {
            
            // 데이터가 더 이상 증가하지 않으면 안정화된 것
            if (current_available == last_available) {
                stable_count++;
                if (stable_count >= 3) {  // 3번 연속 같으면 완료
                    break;
                }
            } 
			else {
                stable_count = 0;
            }
            last_available = current_available;
        }
        
        HAL_Delay(1);
    }
    
    // 데이터가 없으면 타임아웃
    if (get_temp_buffer_available_length() < DXL_MIN_PACKET_SIZE) {
        return DXL_ERROR_TIMEOUT;
    }
    
    // 패킷 파싱 시도
    if (parse_dynamixel_packet(&packet))
    {
        if (id != NULL)
            *id = packet.id;
        
        if (error != NULL && packet.param_length > 0)
            *error = packet.params[0];
        
        if (param_len != NULL)
        {
            if (packet.instruction == 0x55)
            {
                *param_len = (packet.param_length > 1) ? (packet.param_length - 1) : 0;
                if (params != NULL && *param_len > 0)
                {
                    memcpy(params, &packet.params[1], *param_len);
                }
            }
            else
            {
                *param_len = packet.param_length;
                if (params != NULL && *param_len > 0)
                {
                    memcpy(params, packet.params, *param_len);
                }
            }
        }
        
        return DXL_OK;
    }
    
    return DXL_ERROR_TIMEOUT;
}



/**
 * @brief Ping Dynamixel
 */
DXL_Status DXL_Ping(DXL_HandleTypeDef *hdxl, uint8_t id)
{
    DXL_Status status;
    uint8_t rx_id, error;
    uint8_t params[3];
    uint16_t param_len;
    
    status = DXL_SendPacket(hdxl, id, DXL_INST_PING, NULL, 0);
    if(status != DXL_OK)
        return status;
    
    status = DXL_ReceivePacket(hdxl, &rx_id, &error, params, &param_len);
    
    return status;
}

DXL_Status DXL_Clear_Multiturn(DXL_HandleTypeDef *hdxl, uint8_t id)
{
	uint8_t params[5] = {0x01, 0x44, 0x58, 0x4C, 0x22};

	return DXL_SendPacket(hdxl, id, DXL_INST_CLEAR, params, 5);
}

DXL_Status DXL_Clear_Error(DXL_HandleTypeDef *hdxl, uint8_t id)
{
	uint8_t params[5] = { 0x01, 0x45, 0x52, 0x43, 0x4C};

	return DXL_SendPacket(hdxl, id, DXL_INST_CLEAR, params, 5);
}

/**
 * @brief Reboot Dynamixel
 */
DXL_Status DXL_Reboot(DXL_HandleTypeDef *hdxl, uint8_t id)
{
    return DXL_SendPacket(hdxl, id, DXL_INST_REBOOT, NULL, 0);
}

/**
 * @brief Control LED
 */
DXL_Status DXL_SetLED(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t state)
{
    return DXL_WriteByte(hdxl, id, ADDR_LED, state);
}

/**
 * @brief Enable/Disable Torque
 */
DXL_Status DXL_SetTorqueEnable(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t enable)
{
    G_Torque_OnOff = enable;
    return DXL_WriteByte(hdxl, id, ADDR_TORQUE_ENABLE, enable);
}

/**
 * @brief Read 1 byte
 */
DXL_Status DXL_ReadByte(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint8_t *data)
{
    DXL_Status status;
    uint8_t params[4];
    uint8_t rx_params[16];
    uint16_t param_len;
    uint8_t rx_id, error;
    
    // Set address and data length
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = 1;  // Data length low
    params[3] = 0;  // Data length high
    
    status = DXL_SendPacket(hdxl, id, DXL_INST_READ, params, 4);
    if(status != DXL_OK)
        return status;
    
    status = DXL_ReceivePacket(hdxl, &rx_id, &error, rx_params, &param_len);
    if(status != DXL_OK)
        return status;
    
    if(data != NULL && param_len >= 1)
        *data = rx_params[0];
    
    return DXL_OK;
}

/**
 * @brief Read 2 bytes
 */
DXL_Status DXL_ReadWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint16_t *data)
{
    DXL_Status status;
    uint8_t params[4];
    uint8_t rx_params[16];
    uint16_t param_len;
    uint8_t rx_id, error;
    
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = 2;  // Data length low
    params[3] = 0;  // Data length high
    
    status = DXL_SendPacket(hdxl, id, DXL_INST_READ, params, 4);
    if(status != DXL_OK)
        return status;
    
    status = DXL_ReceivePacket(hdxl, &rx_id, &error, rx_params, &param_len);
    if(status != DXL_OK)
        return status;
    
    if(data != NULL && param_len >= 2)
        *data = rx_params[0] | ((uint16_t)rx_params[1] << 8);
   
    return DXL_OK;
}

/**
 * @brief Read 4 bytes
 */
DXL_Status DXL_ReadDWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint32_t *data)
{
    DXL_Status status;
    uint8_t params[4];
    uint8_t rx_params[16];
    uint16_t param_len;
    uint8_t rx_id, error;
    
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = 4;  // Data length low
    params[3] = 0;  // Data length high
    
    status = DXL_SendPacket(hdxl, id, DXL_INST_READ, params, 4);
    if(status != DXL_OK)
        return status;
	
    HAL_Delay(5);  // 5ms 대기
    
    status = DXL_ReceivePacket(hdxl, &rx_id, &error, rx_params, &param_len);
    if(status != DXL_OK)
        return status;
    
    if(data != NULL && param_len >= 4)
    {
        *data = rx_params[0] | 
                ((uint32_t)rx_params[1] << 8) |
                ((uint32_t)rx_params[2] << 16) |
                ((uint32_t)rx_params[3] << 24);
    }
    
    return DXL_OK;
}

/**
 * @brief Write 1 byte
 */
DXL_Status DXL_WriteByte(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint8_t data)
{
    uint8_t params[3];
    
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = data;
    
    return DXL_SendPacket(hdxl, id, DXL_INST_WRITE, params, 3);
}

/**
 * @brief Write 2 bytes
 */
DXL_Status DXL_WriteWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint16_t data)
{
    uint8_t params[4];
    
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = (uint8_t)(data & 0xFF);
    params[3] = (uint8_t)((data >> 8) & 0xFF);
    
    return DXL_SendPacket(hdxl, id, DXL_INST_WRITE, params, 4);
}

/**
 * @brief Write 4 bytes
 */
DXL_Status DXL_WriteDWord(DXL_HandleTypeDef *hdxl, uint8_t id, uint16_t address, uint32_t data)
{
    uint8_t params[6];
    
    params[0] = (uint8_t)(address & 0xFF);
    params[1] = (uint8_t)((address >> 8) & 0xFF);
    params[2] = (uint8_t)(data & 0xFF);
    params[3] = (uint8_t)((data >> 8) & 0xFF);
    params[4] = (uint8_t)((data >> 16) & 0xFF);
    params[5] = (uint8_t)((data >> 24) & 0xFF);
    
    return DXL_SendPacket(hdxl, id, DXL_INST_WRITE, params, 6);
}

/**
 * @brief Set ADDR_VELOCITY_LIMIT
 */
DXL_Status DXL_SetVelocityLimit(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t position)
{
    return DXL_WriteDWord(hdxl, id, ADDR_VELOCITY_LIMIT, (uint32_t)position);
}

/**
 * @brief Set goal position
 */
DXL_Status DXL_SetGoalPosition(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t position)
{
    return DXL_WriteDWord(hdxl, id, ADDR_GOAL_POSITION, (uint32_t)position);
}

/**
 * @brief Set goal velocity
 */
DXL_Status DXL_SetGoalVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t velocity)
{
    return DXL_WriteDWord(hdxl, id, ADDR_GOAL_VELOCITY, (uint32_t)velocity);
}

/**
 * @brief Set goal current
 */
DXL_Status DXL_SetGoalCurrent(DXL_HandleTypeDef *hdxl, uint8_t id, int16_t current)
{
    return DXL_WriteWord(hdxl, id, ADDR_GOAL_CURRENT, (int16_t)current);
}




/**
 * @brief Set profile velocity
 */
DXL_Status DXL_SetProfileVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t velocity)
{
    return DXL_WriteDWord(hdxl, id, ADDR_PROFILE_VELOCITY, velocity);
}



/**
 * @brief Set velocity P Gain
 */
DXL_Status DXL_SetVelocityPGain(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t P_Gain)
{
    return DXL_WriteDWord(hdxl, id, ADDR_VELOCITY_P_GAIN, P_Gain);
}

/**
 * @brief Set velocity I Gain
 */
DXL_Status DXL_SetVelocityIGain(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t I_Gain)
{
    return DXL_WriteDWord(hdxl, id, ADDR_VELOCITY_I_GAIN, I_Gain);
}

/**
 * @brief Set profile acceleration
 */
DXL_Status DXL_SetProfileAcceleration(DXL_HandleTypeDef *hdxl, uint8_t id, uint32_t acceleration)
{
    return DXL_WriteDWord(hdxl, id, ADDR_PROFILE_ACCEL, acceleration);
}

/**
 * @brief Get present position
 */
DXL_Status DXL_GetControllerStatus(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *Status)
{
    return DXL_ReadByte(hdxl, id, ADDR_CONTROLLER_STATUS, (uint8_t*)Status);
}

/**
 * @brief Get present position
 */
DXL_Status DXL_GetPresentPosition(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t *position)
{
    return DXL_ReadDWord(hdxl, id, ADDR_PRESENT_POSITION, (uint32_t*)position);
}

/**
 * @brief Get present velocity
 */
DXL_Status DXL_GetPresentVelocity(DXL_HandleTypeDef *hdxl, uint8_t id, int32_t *velocity)
{
    return DXL_ReadDWord(hdxl, id, ADDR_PRESENT_VELOCITY, (uint32_t*)velocity);
}

/**
 * @brief Get present current
 */
DXL_Status DXL_GetPresentCurrent(DXL_HandleTypeDef *hdxl, uint8_t id, int16_t *current)
{
    return DXL_ReadWord(hdxl, id, ADDR_PRESENT_CURRENT, (uint16_t*)current);
}

/**
 * @brief Get present inverter temperature
 */
DXL_Status DXL_GetPresentInverterTemp(DXL_HandleTypeDef *hdxl, uint8_t id, int8_t *inverter_temp)
{
    return DXL_ReadByte(hdxl, id, ADDR_PRESENT_TEMP, (uint8_t*)inverter_temp);
}

/**
 * @brief Get present motor temperature
 */
DXL_Status DXL_GetPresentMotorTemp(DXL_HandleTypeDef *hdxl, uint8_t id, int8_t *motor_temp)
{
    return DXL_ReadByte(hdxl, id, ADDR_PRESENT_MOTOR_TEMP, (uint8_t*)motor_temp);
}

/**
 * @brief Get present temperature
 */
DXL_Status DXL_GetPresentTemperature(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *temperature)
{
    return DXL_ReadByte(hdxl, id, ADDR_PRESENT_TEMP, temperature);
}

/**
 * @brief Check if motor is moving
 */
DXL_Status DXL_IsMoving(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t *moving)
{
    return DXL_ReadByte(hdxl, id, ADDR_MOVING_STATUS, moving);
}

/**
 * @brief Set operating mode
 */
DXL_Status DXL_SetOperatingMode(DXL_HandleTypeDef *hdxl, uint8_t id, uint8_t mode)
{
    DXL_Status status;
    
    // Torque must be disabled to change operating mode
    status = DXL_SetTorqueEnable(hdxl, id, 0);
    if(status != DXL_OK)
        return status;
    
    HAL_Delay(10);
    
    // Set operating mode
    status = DXL_WriteByte(hdxl, id, ADDR_OPERATING_MODE, mode);
    if(status != DXL_OK)
        return status;
    
//    HAL_Delay(10);
    // Re-enable torque
//    status = DXL_SetTorqueEnable(hdxl, id, 1);
    
    return status;
}
/**
 * @brief 업데이트된 모터 상태 출력 (전류 포함)
 */
void PrintMotorStatusWithCurrent(uint8_t motor_id)
{
    int32_t position, velocity;
    int16_t current;
    uint16_t voltage;
    int8_t inv_temp, motor_temp;
    uint8_t moving;
    
    printf("\r\n=== Motor %d Status ===\r\n", motor_id);
    
    // 위치
    if (DXL_GetPresentPosition(&hdxl, motor_id, &position) == DXL_OK) {
//        printf("Position:  %10ld pulse (%.2f deg)\r\n", position, position * 0.006866f);
    }
    
    // 속도
    if (DXL_GetPresentVelocity(&hdxl, motor_id, &velocity) == DXL_OK) {
//        printf("Velocity:  %10ld (%.2f RPM)\r\n", velocity, velocity * 0.01f);
    }
    
    // 전류 ← 이 부분이 모든 모드에서 읽힘!
    if (DXL_GetPresentCurrent(&hdxl, motor_id, &current) == DXL_OK) {
//        printf("Current:   %10dmA (%.2fA)\r\n", current * 10, current * 0.01f);
    }
    
    // 전압
    if (DXL_ReadWord(&hdxl, motor_id, ADDR_PRESENT_INPUT_VOLT, &voltage) == DXL_OK) {
//        printf("Voltage:   %10.1fV\r\n", voltage * 0.1f);
    }
    
    // 온도
    if (DXL_GetPresentInverterTemp(&hdxl, motor_id, &inv_temp) == DXL_OK) {
        printf("Inv Temp:  %10d°C\r\n", inv_temp);
    }
    
    if (DXL_GetPresentMotorTemp(&hdxl, motor_id, &motor_temp) == DXL_OK) {
        printf("Motor Temp:%10d°C\r\n", motor_temp);
    }
    
    // 이동 상태
    if (DXL_IsMoving(&hdxl, motor_id, &moving) == DXL_OK) {
        printf("Moving:    %s\r\n", (moving & 0x01) ? "Yes" : "No");
    }
    
    printf("====================\r\n\r\n");
}


//####################################################################
// 모드 셋팅  
//####################################################################
/**
 * @brief Mode Setting
 */
void Motor_Mode_Setting(void)
{
	DXL_GetControllerStatus(&hdxl, MOTOR1_ID, &G_Controller_Status);
	if(G_Controller_Status == 0x04){
		DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, OFF);
		HAL_Delay(50);
		DXL_SetLED(&hdxl, MOTOR1_ID, OFF);
		HAL_Delay(50);
	}
	
	DXL_SetOperatingMode(&hdxl, MOTOR1_ID, OP_MODE_VELOCITY);
	HAL_Delay(100);
	DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, ON);
	HAL_Delay(100);
	DXL_SetLED(&hdxl, MOTOR1_ID, ON);
}

//####################################################################
// 위치 제어 예제 동작 
//####################################################################
void PositionModeExample(void)
{
	uint8_t is_moving;

	// Set Operating Mode to Position Control
	printf("Setting Position Mode...\r\n");
	DXL_SetOperatingMode(&hdxl, MOTOR1_ID, OP_MODE_POSITION);
	HAL_Delay(100);

	// Set Profile Velocity and Acceleration
	DXL_SetProfileVelocity(&hdxl, MOTOR1_ID, 3921);		//244
	DXL_SetProfileAcceleration(&hdxl, MOTOR1_ID, 313);	//240

	// Enable Torque
	DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 1);
	HAL_Delay(100);

	// Move to 0 position
	printf("Moving to position 0...\r\n");
	DXL_SetGoalPosition(&hdxl, MOTOR1_ID, 0);

	// Wait until movement complete
	do {
		DXL_IsMoving(&hdxl, MOTOR1_ID, &is_moving);
		HAL_Delay(10);
	} while(is_moving & 0x01);

	HAL_Delay(1000);

	// Move to position 100000
	printf("Moving to position 100000...\r\n");
	DXL_SetGoalPosition(&hdxl, MOTOR1_ID, 100000);

	do {
			DXL_IsMoving(&hdxl, MOTOR1_ID, &is_moving);
			HAL_Delay(10);
	} while(is_moving & 0x01);

	HAL_Delay(1000);

	// Move to position -100000
	printf("Moving to position -100000...\r\n");
	DXL_SetGoalPosition(&hdxl, MOTOR1_ID, -100000);

	do {
		DXL_IsMoving(&hdxl, MOTOR1_ID, &is_moving);
		HAL_Delay(10);
	} while(is_moving & 0x01);

	HAL_Delay(1000);

	// Return to 0
	printf("Returning to position 0...\r\n");
	DXL_SetGoalPosition(&hdxl, MOTOR1_ID, 0);

	do {
		DXL_IsMoving(&hdxl, MOTOR1_ID, &is_moving);
		HAL_Delay(10);
	} while(is_moving & 0x01);

	printf("Position Mode Demo Complete!\r\n");
	HAL_Delay(1000);

	// Disable Torque
	DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 0);
	HAL_Delay(100);
}

//####################################################################
// 속도 제어 예제 동작 
//####################################################################
void VelocityModeExample(void)
{
    printf("Setting Position Mode...\r\n");
    DXL_SetOperatingMode(&hdxl, MOTOR1_ID, OP_MODE_VELOCITY);
    HAL_Delay(100);
		
    // Enable Torque
    DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 1);
    HAL_Delay(500);
		
    // 정방향 회전 (속도: 100)
    DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, 80000);		//528
    HAL_Delay(3000);
    
    // 정지
    DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, 0);
    HAL_Delay(1000);
    
    // 역방향 회전 (속도: -100)
    DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, -90000);
    HAL_Delay(3000);
    
    // 정지
    DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, 0);


    // Disable Torque
    DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 0);
    HAL_Delay(100);
}






