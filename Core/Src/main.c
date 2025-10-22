/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
DXL_HandleTypeDef hdxl;  // Dynamixel handler

int32_t G_Present_Position_1 = 0;
int32_t G_Present_Velocity_1 = 0;
int16_t G_Present_Current_1 = 0;
int16_t G_Present_Current_A = 0;
uint16_t G_Input_Voltage_1 = 0;
float G_Input_Current_1 = 0;

int32_t G_Present_Position_2 = 0;
int32_t G_Present_Velocity_2 = 0;
int16_t G_Present_Current_2 = 0;
uint16_t G_Input_Voltage_2 = 0;
float G_Input_Current_2 = 0;

int8_t inverter_temp = 0, motor_temp = 0;

uint8_t uart1_rx_data;
volatile uint8_t uart1_rx_flag = 0;
uint8_t G_Torque_OnOff = 0;



// �ܺ� ���� ���� 
extern DMA_HandleTypeDef hdma_spi2_rx;
extern DMA_HandleTypeDef hdma_spi2_tx;


// �ӵ� ���� ���� ��������
#define VOLTAGE_TO_VELOCITY_SCALE   20000.0f    // 1V�� 20000 velocity units
#define MAX_VELOCITY_LIMIT         3900        // �ִ� �ӵ� ����
#define MIN_VELOCITY_LIMIT        -3900        // �ּ� �ӵ� ����
#define VOLTAGE_DEADZONE           0.1f         // 0.1V ������

// �ӵ� ���� Ȱ��ȭ �÷���
volatile bool g_realtime_control_enable = false;

// ������ ������
volatile uint32_t g_debug_process_count = 0;
volatile uint32_t g_debug_data_ready_count = 0;
volatile uint32_t g_debug_drdy_low_count = 0;
volatile uint8_t g_debug_ads_state = 0;

// �ǽð� ���� ����ȭ ������
volatile float g_voltage_offset_ch01 = 0.0f;    // CH0-1 ���� ������
volatile float g_voltage_offset_ch23 = 0.0f;    // CH2-3 ���� ������
volatile bool g_auto_zero_mode = false;         // �ڵ� ���� ���
volatile uint32_t g_sample_count = 0;           // ���ø� ī��Ʈ

// ���͸� ���� ������
#define FILTER_SIZE 5
volatile float g_ch01_filter_buffer[FILTER_SIZE] = {0};
volatile float g_ch23_filter_buffer[FILTER_SIZE] = {0};
volatile uint8_t g_filter_index = 0;

// ���� ����͸�
volatile uint32_t g_max_process_time = 0;       // �ִ� ó�� �ð�
volatile uint32_t g_avg_process_time = 0;       // ��� ó�� �ð�

//---------------------------------------------------------------
// ADS1015 �ڵ�

// ���� ������ ���� ����
volatile float voltage_ch01 = 0.0f;  // ä�� 0-1 ���� ����
volatile float voltage_ch23 = 0.0f;  // ä�� 2-3 ���� ����
volatile int16_t raw_ch01 = 0;       // ä�� 0-1 ���� ��
volatile int16_t raw_ch23 = 0;       // ä�� 2-3 ���� ��
float ch01_voltage = 0;
float ch23_voltage = 0;

// ������ ���� ������ (main.c�� ���� ���� �κп� �߰�)
volatile float g_deadzone_threshold = 0.00013f;  // ��0.00013V ������
volatile bool g_deadzone_enable = 1;          // ������ ��� Ȱ��ȭ

// 4ä�� single-ended ���� 
volatile float voltage_ch0 = 0.0f;
volatile float voltage_ch1 = 0.0f;
volatile float voltage_ch2 = 0.0f;
volatile float voltage_ch3 = 0.0f;
volatile int16_t raw_ch0 = 0;
volatile int16_t raw_ch1 = 0;
volatile int16_t raw_ch2 = 0;
volatile int16_t raw_ch3 = 0;

// offset ������ (4ä�ο�)
volatile float g_voltage_offset_ch0 = 0.0f;
volatile float g_voltage_offset_ch1 = 0.0f;
volatile float g_voltage_offset_ch2 = 0.0f;
volatile float g_voltage_offset_ch3 = 0.0f;

uint8_t G_Controller_Status = 0;




// HUART1 PC 통신용 DMA 버퍼
uint8_t pc_dma_rx_buffer[PC_DMA_BUFFER_SIZE];
uint8_t pc_packet_buffer[PC_PACKET_SIZE];
volatile uint16_t pc_rx_head = 0;
volatile uint16_t pc_rx_tail = 0;
volatile uint8_t pc_packet_ready = 0;
volatile uint32_t pc_last_rx_time = 0;  // 마지막 수신 시간 추가

uint8_t pc_temp_buffer[PC_TEMP_BUFFER_SIZE];
volatile uint16_t pc_temp_head = 0;
volatile uint16_t pc_temp_tail = 0;





/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C3_Init(void);
/* USER CODE BEGIN PFP */
void ProcessCommand(uint8_t cmd);
uint8_t Parse_PC_Packet(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

uint32_t iter_while = 0, iter_time1 = 0, iter_time2 = 0;
uint8_t Toggle = 0;
int32_t G_DYC1_velocity = 0, G_DYC2_velocity = 0;
float weightX, weightY;

volatile bool g_use_main_loop_processing = true;  // �⺻������ ���� ���� ���

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
//	if (huart->Instance == USART1) {
//		uart1_rx_flag = 1;
//		HAL_UART_Receive_IT(&huart1, &uart1_rx_data, 1);	// 다음 수신을 위해 인터럽트 재활성화
//	}
}

void transfer_exact_data_to_temp_buffer(uint16_t data_length)
{
    // ��Ȯ�� ���̸�ŭ�� ������ ����
    for (uint16_t i = 0; i < data_length; i++) {
        uint32_t temp_tail = temp_rx_tail;
        uint32_t next_temp_tail = (temp_tail + 1) % TEMP_BUFFER_SIZE;
        
        // �����÷ο� ����
        if (next_temp_tail == temp_rx_head) {
            temp_rx_head = (temp_rx_head + 1) % TEMP_BUFFER_SIZE;
        }
        
        temp_rx_buffer[temp_tail] = dma_rx_buffer[i];
        temp_rx_tail = next_temp_tail;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

}


// UART ���� �Ϸ� (Idle Line) �ݹ�
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
	if(huart == &huart3)	// ���̳��ͼ� UART Ȯ��
	{
        rxidle_length = Size;        //��Ȯ�� ���� ����
        rxidle_ready = 1;            //���� �Ϸ� �÷���
		// ��Ȯ�� ���̸�ŭ�� �ӽ� ���۷� ����
        transfer_exact_data_to_temp_buffer(Size);
		// DMA �����
		HAL_UARTEx_ReceiveToIdle_DMA(huart, dma_rx_buffer, sizeof(dma_rx_buffer));	//UART ������ IDLE ���°� �Ǹ� (��Ŷ ���� �Ϸ�) ��� ���� �Ϸ�
	}
	else if(huart == &huart1) {  
			__disable_irq();  // 인터럽트 보호
			
			for (uint16_t i = 0; i < Size; i++) {
				uint16_t next_tail = (pc_temp_tail + 1) % PC_TEMP_BUFFER_SIZE;
				
				// 오버플로우 방지
				if (next_tail != pc_temp_head) {
					pc_temp_buffer[pc_temp_tail] = pc_dma_rx_buffer[i];
					pc_temp_tail = next_tail;
				} 
				else {
					// 버퍼 풀 - 가장 오래된 데이터 버림
					pc_temp_head = (pc_temp_head + 1) % PC_TEMP_BUFFER_SIZE;
					pc_temp_buffer[pc_temp_tail] = pc_dma_rx_buffer[i];
					pc_temp_tail = next_tail;
				}
			}
			
			__enable_irq();
			
			// 수신 시간 업데이트
			pc_last_rx_time = HAL_GetTick();
			
			HAL_UARTEx_ReceiveToIdle_DMA(&huart1, pc_dma_rx_buffer, PC_DMA_BUFFER_SIZE);
		}
}



void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        iter_time2++;  // ���� ī����
        
        // 10ms���� ADS1015 �б�
        if (iter_time2 % 10 == 0) {
            //ADS1015_TimerRead();
        }
    }
}



/**
  * @brief  Process keyboard command
*/
void ProcessCommand(uint8_t cmd)
{		
    printf("%c\r\n", cmd);  // Echo the command
    
	switch(cmd)
	{
		case '1':
			printf("\r\n=== Position Mode Demo ===\r\n");
			PositionModeExample();
			break;

		case '2':
			printf("\r\n=== Velocity Mode Demo ===\r\n");
			VelocityModeExample();
			break;

		case '3':
			printf("LED ON\r\n");
			DXL_SetLED(&hdxl, MOTOR1_ID, 1);
			break;

		case '4':
			printf("LED OFF\r\n");
			DXL_SetLED(&hdxl, MOTOR1_ID, 0);
			break;

		case '5':
			printf("\r\n=== Motor Status ===\r\n");

			DXL_Status status;

			status = DXL_GetPresentPosition(&hdxl, MOTOR1_ID, &G_Present_Position_1);
			if(status == DXL_OK) {
				printf("Position: %ld [pulse]\r\n", G_Present_Position_1);
			} 
			else {
				printf("Position read failed: Error %d\r\n", status);
			}

			status = DXL_GetPresentVelocity(&hdxl, MOTOR1_ID, &G_Present_Velocity_1);
			if(status == DXL_OK) {
				printf("Velocity: %ld\r\n", G_Present_Velocity_1);
			} 
			else {
				printf("Velocity read failed: Error %d\r\n", status);
			}

			status = DXL_GetPresentCurrent(&hdxl, MOTOR1_ID, &G_Present_Current_1);
			if(status == DXL_OK) {
				printf("Current: %d\r\n", G_Present_Current_1);
			} 
			else {
				printf("Current read failed: Error %d\r\n", status);
			}

			status = DXL_ReadWord(&hdxl, MOTOR1_ID, ADDR_PRESENT_INPUT_VOLT, &G_Input_Voltage_1);
			if(status == DXL_OK) {
				printf("Input Voltage: %.1f [V]\r\n", G_Input_Voltage_1 * 0.1);
			} 
			else {
				printf("Voltage read failed: Error %d\r\n", status);
			}

			status = DXL_GetPresentInverterTemp(&hdxl, MOTOR1_ID, &inverter_temp);
			if(status == DXL_OK) {
				printf("Inverter Temp: %d [C]\r\n", inverter_temp);
			} 
			else {
				printf("Inverter Temp read failed: Error %d\r\n", status);
			}

			status = DXL_GetPresentMotorTemp(&hdxl, MOTOR1_ID, &motor_temp);
			if(status == DXL_OK) {
				printf("Motor Temp: %d [C]\r\n", motor_temp);
			} 
			else {
				printf("Motor Temp read failed: Error %d\r\n", status);
			}
			break;

		case '6':
			printf("Torque Enabled\r\n");
			DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 1);
			break;

		case '7':
			printf("Torque Disabled (Motor Stopped)\r\n");
			DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 0);
			break;

		case '8':
			printf("Set Custom Velocity Mode\r\n");
			printf("Use '+' to increase, '-' to decrease, 's' to stop\r\n");

			// Velocity Mode ����
			DXL_SetOperatingMode(&hdxl, MOTOR1_ID, OP_MODE_VELOCITY);
			HAL_Delay(100);
			DXL_SetTorqueEnable(&hdxl, MOTOR1_ID, 1);
			HAL_Delay(100);
			break;

		case '=':
		case '+':
			G_DYC1_velocity += 100.0f;
			if(G_DYC1_velocity > 12000)
				G_DYC1_velocity = 12000; // �ִ밪 ����
			//UNIST_SetGoalVelocity(&hdxl, MOTOR1_ID, G_DYC1_velocity);
			DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, G_DYC1_velocity);
			printf("Motor G_DYC1_velocity: %d\r\n", G_DYC1_velocity);
			break;

		case '-':
			G_DYC1_velocity -= 100.0f;
			if(G_DYC1_velocity < -12000) 
				G_DYC1_velocity = -12000; // �ּҰ� ����
			//UNIST_SetGoalVelocity(&hdxl, MOTOR1_ID, G_DYC1_velocity);
			DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, G_DYC1_velocity);
			printf("Motor G_DYC1_velocity: %d\r\n", G_DYC1_velocity);
			break;

		case 'a':
		case 'A':
			printf("Motor stopped\r\n");
			DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, 0);
			break;

		case '0':
			PrintMenu();
			break;

		case 'P':
		case 'p':
			printf("\r\n=== Ping Test ===\r\n");
			for(uint8_t id = 1; id <= 2; id++) {
				if(DXL_Ping(&hdxl, id) == DXL_OK) {
					printf("Motor found at ID: %d\r\n", id);
				}
			}
			break;
			
        case 'i':  // I2C ���� ��ĵ
        case 'I':
            printf("\r\n=== I2C Bus Scan ===\r\n");
            Example_I2C_ScanBus();
            break;

		case 'l':
		case 'L':
			status = DXL_SetLED(&hdxl, MOTOR1_ID, 1);
			printf("LED ON: %s\r\n", (status == DXL_OK) ? "Success" : "Failed");
			HAL_Delay(500);
			status = DXL_SetLED(&hdxl, MOTOR1_ID, 0);
			printf("LED OFF: %s\r\n", (status == DXL_OK) ? "Success" : "Failed");
			break;

		case '\r':
		case '\n':
			// ����Ű�� ����
			return;

		default:
			printf("Invalid command! Press '0' for menu.\r\n");
			break;
	}
    
    if(cmd != '0' && cmd != '\r' && cmd != '\n')
        printf("\r\nEnter command: ");
}

/**
 * @brief PC 수신 버퍼 클리어
 */
void Clear_PC_RX_Buffer(void)
{
    __disable_irq();
    
    pc_rx_head = 0;
    pc_rx_tail = 0;
    pc_packet_ready = 0;
    memset((void*)pc_dma_rx_buffer, 0, PC_DMA_BUFFER_SIZE);
    memset(pc_packet_buffer, 0, PC_PACKET_SIZE);
    
    __enable_irq();
    
    printf("PC RX Buffer cleared (timeout)\r\n");
}

/**
 * @brief PC 수신 타임아웃 체크
 */
void Check_PC_RX_Timeout(void)
{
    // 버퍼에 데이터가 있고, 마지막 수신으로부터 PC_RX_TIMEOUT_MS 이상 경과했는지 확인
    if ((pc_rx_head != pc_rx_tail) && (pc_last_rx_time > 0)) {
        uint32_t elapsed = HAL_GetTick() - pc_last_rx_time;
        
        if (elapsed >= PC_RX_TIMEOUT_MS) {
            printf("PC RX timeout detected (%lu ms)\r\n", elapsed);
            Clear_PC_RX_Buffer();
            pc_last_rx_time = 0;  // 타임아웃 카운터 리셋
        }
    }
}

/**
 * @brief Checksum 계산
 */
uint8_t Calculate_Checksum(uint8_t *data, uint16_t length)
{
    uint8_t sum = 0;
    
    for (uint16_t i = 1; i < length - 1; i++) {
        sum += data[i];
    }
    
    return (~sum + 1) & 0xFF;

}

/**
 * @brief PC 패킷 파싱 (0xFF 시작, 15바이트, Checksum)
 */
uint8_t Parse_PC_Packet(void)
{
    uint16_t available_bytes = 0;
    
    __disable_irq();
    if (pc_temp_tail >= pc_temp_head) {
        available_bytes = pc_temp_tail - pc_temp_head;
    } 
	else {
        available_bytes = (PC_TEMP_BUFFER_SIZE - pc_temp_head) + pc_temp_tail;
    }
    __enable_irq();
    
    // 최소 패킷 크기 확인
    if (available_bytes < PC_PACKET_SIZE) {
        return 0;
    }
    
    // 0xFF 시작 바이트 찾기
    while (available_bytes >= PC_PACKET_SIZE) {
        __disable_irq();
        uint8_t start_byte = pc_temp_buffer[pc_temp_head];
        __enable_irq();
        
        if (start_byte == 0xFF) {
            __disable_irq();
            for (uint8_t i = 0; i < PC_PACKET_SIZE; i++) {
                uint16_t idx = (pc_temp_head + i) % PC_TEMP_BUFFER_SIZE;
                pc_packet_buffer[i] = pc_temp_buffer[idx];
            }
            __enable_irq();
            
            // Checksum 검증
            uint8_t calculated_checksum = Calculate_Checksum(pc_packet_buffer, PC_PACKET_SIZE);
            uint8_t received_checksum = pc_packet_buffer[PC_PACKET_SIZE - 1];
            
            if (calculated_checksum == received_checksum) {
                __disable_irq();
                pc_temp_head = (pc_temp_head + PC_PACKET_SIZE) % PC_TEMP_BUFFER_SIZE;
                __enable_irq();
                
                pc_last_rx_time = HAL_GetTick();
                return 1;  // 성공
            } 
			else {
                // Checksum 오류 - 1바이트 스킵
                printf("Checksum error: calc=0x%02X, recv=0x%02X\r\n", calculated_checksum, received_checksum);
                __disable_irq();
                pc_temp_head = (pc_temp_head + 1) % PC_TEMP_BUFFER_SIZE;
                __enable_irq();
            }
        } 
		else {
            // 시작 바이트 아님 - 1바이트 스킵
            __disable_irq();
            pc_temp_head = (pc_temp_head + 1) % PC_TEMP_BUFFER_SIZE;
            __enable_irq();
        }
        
        // 사용 가능한 바이트 재계산
        __disable_irq();
        if (pc_temp_tail >= pc_temp_head) {
            available_bytes = pc_temp_tail - pc_temp_head;
        } 
		else {
            available_bytes = (PC_TEMP_BUFFER_SIZE - pc_temp_head) + pc_temp_tail;
        }
        __enable_irq();
    }
    
    return 0;
}

/**
 * @brief PC 패킷 처리 함수
 */
void Process_PC_Packet(void)
{
    // 패킷 데이터 처리
    printf("PC Packet received: ");
    for (uint8_t i = 0; i < PC_PACKET_SIZE; i++) {
        printf("0x%02X ", pc_packet_buffer[i]);
    }
    printf("\r\n");
    // 여기에 패킷 파싱 추가 




    // 패킷 처리 완료 후 타임아웃 카운터 리셋
    if (pc_rx_head == pc_rx_tail) {
        pc_last_rx_time = 0;  // 버퍼가 비었으면 타이머 리셋
    }
}

/**
  * @brief  DMA RX 완료 콜백 (HAL에서 호출)
  */


// I2C ���� ��ĵ
void Test_I2C_Scan(void)
{
    uint8_t devices[20];
    uint8_t count = I2C_ScanBus(&hi2c3, devices, 20);
    printf("Found %d devices\r\n", count);
}




/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */
//------------------------------------------
// Ÿ�̸� ��ŸƮ 
	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_Base_Start(&htim2);

//------------------------------------------
// UART �ʱ�ȭ
	rxidle_ready = 0;
	rxidle_length = 0;

	DXL_Init(&hdxl, &huart3, GPIOB, GPIO_PIN_7);
	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, pc_dma_rx_buffer, PC_DMA_BUFFER_SIZE);
	__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);				// Half-Transfer IRQ 비활성화

//	HAL_UART_Receive_IT(&huart1, &uart1_rx_data, 1);	// UART1 인터럽트 수신 시작 (키보드 입력용)
//------------------------------------------
// ADS1015 �ʱ�ȭ
	if (ADS1015_Init(&hads1015, &hi2c3, ADS1015_ADDR_GND) == ADS1015_OK) {
		ADS1015_SetGain(&hads1015, ADS1015_GAIN_TWOTHIRDS);//ADS1015_GAIN_ONE
	
		// ������ �ʱ� ����
		ADS1015_SetDeadzone(0.00014f, true);  // ��0.00013V ������ Ȱ��ȭ

		// �ڵ� ���� ����
		HAL_Delay(200);
		ADS1015_AutoZeroCalibration_AllChannels();
	}
	else {
		printf("ADS1015 initialization failed!\r\n");
		Error_Handler();
	}
	
//------------------------------------------
// Motor Control  �ʱ�ȭ 
	Motor_Mode_Setting();


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1)
	{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	
#if 0 //[[ YI-YOO_ 2025.10.14_BEGIN -- 키보드 입력
		if(uart1_rx_flag)		// 시리얼 입력 처리
		{
			uart1_rx_flag = 0;
			ProcessCommand(uart1_rx_data);
		}
#else
		if (Parse_PC_Packet()) {
			Process_PC_Packet();
		}
#endif
		 
		if(iter_while % 10 == 0){			// 압력 센서 읽기 
			ADS1015_ReadAllChannels_WithOffset();		// 4채널 읽기
			//printf("voltage_ch0 - %f",voltage_ch0);
			//printf("voltage_ch1 - %f",voltage_ch1);
			//printf("voltage_ch2 - %f",voltage_ch2);
			//printf("voltage_ch3 - %f",voltage_ch3);
		}
		if(iter_while % 2 == 0){
			if(G_Torque_OnOff)
				DXL_SetGoalVelocity(&hdxl, MOTOR1_ID, G_DYC1_velocity);
		}
		if(iter_while % 5 == 0){
			if (DXL_GetPresentCurrent(&hdxl, MOTOR1_ID, &G_Present_Current_1) == DXL_OK){
				G_Present_Current_A = G_Present_Current_1 * 0.01f;
				//printf("Current:	 %10dmA (%.2fA)\r\n", G_Present_Current_1 * 10, G_Present_Current_1 * 0.01f);
			}
		}
		
		if(Limit_SW2_Input)
			LD2_On;			
		else
			LD2_Off;
		iter_while++;		// 8ms
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_USART3
                              |RCC_PERIPHCLK_I2C3|RCC_PERIPHCLK_TIM1
                              |RCC_PERIPHCLK_TIM2;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.I2c3ClockSelection = RCC_I2C3CLKSOURCE_HSI;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x0010020A;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED3;
  htim2.Init.Period = 71999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 1000000;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED_DIN_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Limit_SW1_Pin Limit_SW2_Pin Emergency_SW_Pin */
  GPIO_InitStruct.Pin = Limit_SW1_Pin|Limit_SW2_Pin|Emergency_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_DIN_Pin */
  GPIO_InitStruct.Pin = LED_DIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_DIN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_DOUT_Pin */
  GPIO_InitStruct.Pin = LED_DOUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LED_DOUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();

  // ���� �߻� �� ���� ��� ����
//  motor_emergency_stop();
  
  printf("Error Handler: Emergency stop executed\r\n");
  	
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
