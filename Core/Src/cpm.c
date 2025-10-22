/*
 * cpm.c
 *
 *  Created on: Sep 21, 2025
 *      Author: duseo
 */
#include "cpm.h"
#include "cpm_structures.h"

void initialize_system(void)
{

}

uint8_t initialize_motor_status(void)
{
	switch (DXL_ReadByte(&hdxl, mtr.id, ADDR_STATUS_RETURN_LEVEL, &mtr.status_return_level))
	{
	case DXL_ERROR_TIMEOUT:
		return DXL_ERROR_TIMEOUT + 0xA0;				//[Yi-Yoo$20251015]_1 :
	case DXL_ERROR_CRC:
		return DXL_ERROR_CRC + 0xA0;						//[Yi-Yoo$20251015]_1 :
	case DXL_ERROR_PARAM:
		return DXL_ERROR_PARAM + 0xA0;						//[Yi-Yoo$20251015]_1 :
	case DXL_ERROR_TX:
		return DXL_ERROR_TX + 0xA0;		//[Yi-Yoo$20251015]_1 :
	case DXL_ERROR_RX:
		return DXL_ERROR_RX + 0xA0;		//[Yi-Yoo$20251015]_1 :
	default:
		break;
	}

	reset_motor_status();

	switch (mtr.error_code)
	{
	case ERR_NO_ERROR:
		return ERR_NO_ERROR;
	case ERR_MULTI_TURN:
		DXL_Clear_Multiturn(&hdxl, mtr.id);
		// Wait for multi turn error recovery, it takes a while
		HAL_Delay(3000);
		DXL_ReadByte(&hdxl, mtr.id, ADDR_ERROR_CODE, &mtr.dxl_error_code);
		if (mtr.dxl_error_code != ERR_NO_ERROR)
		{
			return mtr.dxl_error_code;
		}
		else
		{
			return ERR_NO_ERROR;
		}
	default:
		return mtr.dxl_error_code;
	}
}

void reset_motor_status(void)
{
	mtr.id = MOTOR1_ID;
	mtr.baudrate = BAUDRATE_1M;
	// DXL_Status DXL_WriteByte(&hdxl, mtr.id, addr, uint8_t data)
	// DXL_Status DXL_WriteWord(&hdxl, mtr.id, addr, uint16_t data)
	// DXL_Status DXL_WriteDWord(&hdxl, mtr.id, addr, uint32_t, data)
	// DXL_Status DXL_ReadByte(&hdxl, mtr.id, addr, uint8_t *data)
	// DXL_Status DXL_ReadWord(&hdxl, mtr.id, addr, uint16_t *data)
	// DXL_Status DXL_ReadDword(&hdxl, mtr.id, addr, uint32_t *data)
	// status return level -> <write>
	DXL_WriteByte(&hdxl, mtr.id, ADDR_STATUS_RETURN_LEVEL, RETURN_TO_PING_AND_READ);
	DXL_ReadByte(&hdxl, mtr.id, ADDR_STATUS_RETURN_LEVEL, &mtr.status_return_level);
	// torque off
	DXL_WriteByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, DISABLE);
	DXL_ReadByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, &mtr.torque_enable);
	// operating_mode . <write> velocity
	DXL_WriteByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, OP_MODE_VELOCITY);
	DXL_ReadByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, &mtr.operating_mode);
	// current_limit . <write> 20A (200)
	DXL_WriteWord(&hdxl, mtr.id, ADDR_CURRENT_LIMIT, LIM_CURRENT);
	DXL_ReadWord(&hdxl, mtr.id, ADDR_CURRENT_LIMIT, &mtr.current_limit);
	// acceleration_limit; . <write> ()
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_ACCELERATION_LIMIT, LIM_ACCELERATION);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_ACCELERATION_LIMIT, &mtr.acceleration_limit);
	// velocity_limit . <write> ()
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_VELOCITY_LIMIT, LIM_VELOCITY);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_VELOCITY_LIMIT, &mtr.velocity_limit);
	// upper_pos_lim . <write> 0 ()
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_MAX_POSITION_LIMIT, LIM_ROM_FLEXION);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_MAX_POSITION_LIMIT, &mtr.upper_pos_lim);
	// lower_pos_lim . <write> 130 ()
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_MIN_POSITION_LIMIT, LIM_ROM_EXTENSION);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_MIN_POSITION_LIMIT, &mtr.lower_pos_lim);
	// controller_state <read>
	DXL_ReadByte(&hdxl, mtr.id, ADDR_CONTROLLER_STATUS, &mtr.controller_state);
	// profile acceleration . pass
	// profile velocity . pass
	// current_offset . pass
	// velocity offset . pass
	mtr.goal_current = 0;
	mtr.goal_velocity = 0;
	mtr.goal_position = 0;
	// present current <read>
	DXL_ReadWord(&hdxl, mtr.id, ADDR_PRESENT_CURRENT, &mtr.present_current);
	// present velocity <read>
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_PRESENT_VELOCITY, &mtr.present_velocity);
	// present position pulse <read>
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_PRESENT_POSITION, &mtr.present_position_pulse);
	// inverter temp. <read>
	DXL_ReadByte(&hdxl, mtr.id, ADDR_PRESENT_TEMP, &mtr.inverter_temp);
	// motor temp. <read>
	DXL_ReadByte(&hdxl, mtr.id, ADDR_PRESENT_MOTOR_TEMP, &mtr.motor_temp);
	// error code <read>
	DXL_ReadByte(&hdxl, mtr.id, ADDR_ERROR_CODE, &mtr.dxl_error_code);
}

void reset_control_status(void)
{
	ctr.target_angle = 0.0f;
	ctr.direction = FLEXION;
	ctr.rom_flexion = 0.0f;
	ctr.rom_extension = 130.0f;

	ctr.pos_present = 0.0f;
	ctr.pos_previous = 0.0f;
	ctr.current_present = 0.0f;
	ctr.current_previous = 0.0f;
	ctr.velocity = 0.0f;
	ctr.cmd_vel = 0.0f;
}

#define RX_BUFFER_SIZE 200
#define TX_BUFFER_SIZE 200

void reset_communication_status(void)
{
	memset(comm.rx_buffer, 0x00, sizeof(char) * RX_BUFFER_SIZE);
	memset(comm.tx_buffer, 0x00, sizeof(char) * TX_BUFFER_SIZE);
	comm.msg_rcv_flag = FALSE;
	comm.msg_send_req_flag = FALSE;
	comm.error_code = ERR_NO_ERROR;
}

void reset_assessment_status(void)
{
	as_s.as_mode = 0xFF;
	as_s.rom_extension = LIM_ROM_EXTENSION;
	as_s.rom_flexion = LIM_ROM_FLEXION;
	as_s.spasm_th = 0.0f;
	as_s.speed = 0.0f;
	as_s.jog_enabled = DISABLE;
}

void reset_assessment_parameters(void)
{
	as_p.rom_extension_set = 0;
	as_p.rom_flexion_set = 0;
	as_p.spasm_sensitivity = SPASM_SENS_12KGF;
	as_p.extension_resist_level = RESIST_NO_RESIST;
	as_p.extension_assist_level = ASSIST_NO_ASSIST;
	as_p.flexion_resist_level = RESIST_NO_RESIST;
	as_p.flexion_assist_level = ASSIST_NO_ASSIST;
	as_p.speed_level = SPEED_35DEG_MIN;
}

void reset_training_status(void)
{
	tr_s.mode = 0xFF;
	tr_s.tr_status = TR_STATUS_PAUSE;

	tr_s.target_angle = 0.0f;

	tr_s.pause_on_end_flag = FALSE;
	tr_s.oscilation_flag = FALSE;
	tr_s.pause_flag = FALSE;
	tr_s.direction_change_pause_start_time = 0;
	tr_s.pause_on_end_start_time = 0;
	tr_s.pause_start_time = 0;
	tr_s.training_start_time = 0;
	tr_s.cycle_cnt = 0;
	tr_s.oscilation_cnt = 0;
	tr_s.oscilation_location = 0xFF;
	tr_s.direction = 0xFF;
}

void reset_training_parameters(void)
{
	tr_p.mode = 0xFF;

	tr_p.speed_level = SPEED_35DEG_MIN;
	tr_p.assist_extension_level = ASSIST_NO_ASSIST;
	tr_p.assist_flexion_level = ASSIST_NO_ASSIST;
	tr_p.resist_extension_level = RESIST_NO_RESIST;
	tr_p.resist_flexion_level = RESIST_NO_RESIST;
	tr_p.rom_extension_set = LIM_ROM_EXTENSION;
	tr_p.rom_flexion_set = LIM_ROM_FLEXION;
	tr_p.spasm_sensitivity = SPASM_SENS_12KGF;
	tr_p.timer_min = 0;
	tr_p.timer_sec = 0;

	tr_p.pause_on_end_duration = 0;

	tr_p.speed = 0.0f;
	tr_p.assist_extension_force = 0.0f;
	tr_p.assist_flexion_force = 0.0f;
	tr_p.resist_extension_force = 0.0f;
	tr_p.resist_flexion_force = 0.0f;
	tr_p.rom_flexion = (float)tr_p.rom_flexion;
	tr_p.rom_extension = (float)tr_p.rom_extension;
	tr_p.spasm_threshold = 0.0f;

	tr_p.timeout = 0;
	tr_p.pause_on_end_enable = DISABLE;
	tr_p.oscilation_enable = DISABLE;
	tr_p.comfort_zone_enable = DISABLE;
}

void reset_warm_up_status(void)
{
	wu_s.wu_status = 0xFF;
	wu_s.target_extension_angle = 0.0f;
	wu_s.target_flexion_angle = 0.0f;
	wu_s.direction = FLEXION;
	wu_s.rom_extension_reached = FALSE;
	wu_s.rom_flexion_reached = FALSE;
	wu_s.process_end_flag = FALSE;
	wu_s.direction_change_pause_start_time = 0;
	wu_s.pause = FALSE;
}

void reset_warm_up_parameters(void)
{
	wu_p.speed_level = SPEED_STOP;
	wu_p.next_mode = 0xFF;
	wu_p.speed = 0.0f;
	wu_p.rom_flexion = (float)LIM_ROM_FLEXION;
	wu_p.rom_extension = (float)LIM_ROM_EXTENSION;
	wu_p.rom_center = (wu_p.rom_flexion + wu_p.rom_extension) / 2.0;
	wu_p.comfort_zone_enable = DISABLE;
}

void reset_cool_down_status(void)
{
	cd_s.cd_status = 0xFF;
	cd_s.target_extension_angle = 0.0;
	cd_s.target_flexion_angle = 0.0;
	cd_s.direction = EXTENSION;
	cd_s.process_end_flag = FALSE;
	cd_s.direction_change_pause_start_time = 0;
	cd_s.pause_enabled = FALSE;
	cd_s.pause = FALSE;
}

void reset_cool_down_parameters(void)
{
	cd_p.speed_level = SPEED_STOP;
	cd_p.next_mode = 0xFF;
	cd_p.speed = 0.0f;
	cd_p.rom_flexion = (float)LIM_ROM_FLEXION;
	cd_p.rom_extension = (float)LIM_ROM_EXTENSION;
	cd_p.rom_center = (cd_p.rom_flexion + cd_p.rom_extension) / 2.0;
	cd_p.comfort_zone_enable = FALSE;
}

void reset_jog_status(void)
{
	j_s.target_angle = 0.0f;
	j_s.speed = 0.0;
	j_s.speed_level = SPEED_STOP;
	j_s.direction = FLEXION;
}

void reset_system_status(void)
{
	sys.mode = STATUS_POWER_OFF;
	sys.mode_prev = 0xFF;
	sys.motor_torque = FALSE;
	sys.error_code = ERR_NO_ERROR;
	sys.position_pulse_offset = 0;
	sys.current_offset = 0;
	sys.cancel_action_cool_down_flag = FALSE;
	sys.cancel_action_stop_time = 0;
	sys.error_cool_down_flag = FALSE;
	sys.initialized = FALSE;
}

void reset_spasm_status(void)
{
	spasm.overload_cnt = 0;
	spasm.sensitivity = SPASM_SENS_12KGF;
	spasm.detect_cnt = 0;
	spasm.detect_flag = FALSE;
}

void reset_led_status(void)
{
	led_s.red = 0x00;
	led_s.green = 0x00;
	led_s.blue = 0x00;
	led_s.enable = FALSE;
}

void reset_pressure_sensor(void)
{
	memset(prs.offset, 0x00, sizeof(int16_t) * 4);
	memset(prs.read_value, 0x00, sizeof(int16_t) * 4);
	memset(prs.volt_value, 0x00, sizeof(float) * 4);
	memset(prs.ready, 0x00, sizeof(uint8_t) * 4);
	prs.force_sum_upper_left = 0.0f;
	prs.force_sum_upper_right = 0.0f;
	prs.force_sum_lower_left = 0.0f;
	prs.force_sum_lower_right = 0.0f;
	prs.force_upper = 0.0f;
	prs.force_lower = 0.0f;
	prs.sample_cnt = 0;
}

void reset_switch_status(void)
{
	sw.upper_limit = FALSE;
	sw.lower_limit = FALSE;
	sw.e_stop = FALSE;
}

void update_loadcell_data(void)
{

}

void update_pressure_sensor_data(void)
{

}


float get_motor_speed(uint8_t speed_level)
{
	switch (speed_level)
	{
	case SPEED_80DEG_MIN:
		return 80.0f;
	case SPEED_125DEG_MIN:
		return 125.0f;
	case SPEED_150DEG_MIN:
		return 150.0f;
	case SPEED_175DEG_MIN:
		return 175.0f;
	case SPEED_220DEG_MIN:
		return 220.0f;
	case SPEED_265DEG_MIN:
		return 265.0f;
	case SPEED_310DEG_MIN:
		return 310.0f;
	case SPEED_355DEG_MIN:
		return 355.0f;
	case SPEED_400DEG_MIN:
		return 400.0f;
	default:
		return 35.0f; // SPEED_35DEG_MIN
	}
}

void set_motor_speed(uint8_t speed_level, int8_t direction)
{
	int32_t target_speed;
	switch(speed_level)
	{
	case SPEED_35DEG_MIN:
		target_speed = (int32_t)SPEED_35DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_80DEG_MIN:
		target_speed = (int32_t)SPEED_80DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_125DEG_MIN:
		target_speed = (int32_t)SPEED_125DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_150DEG_MIN:
		target_speed = (int32_t)SPEED_150DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_175DEG_MIN:
		target_speed = (int32_t)SPEED_175DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_220DEG_MIN:
		target_speed = (int32_t)SPEED_220DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_265DEG_MIN:
		target_speed = (int32_t)SPEED_265DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_310DEG_MIN:
		target_speed = (int32_t)SPEED_310DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_355DEG_MIN:
		target_speed = (int32_t)SPEED_355DPM_TO_RPM * (int32_t)direction;
		break;
	case SPEED_400DEG_MIN:
		target_speed = (int32_t)SPEED_400DPM_TO_RPM * (int32_t)direction;
		break;
	default:
		target_speed = (int32_t)SPEED_STOP;
		break;
	}

	DXL_WriteDWord(&hdxl, mtr.id, ADDR_GOAL_VELOCITY, (uint32_t)target_speed);
}

void set_motor_torque(uint8_t enable)
{
	if(enable == ENABLE)
	{
		DXL_WriteByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, ENABLE);
	}
	else if (enable == DISABLE)
	{
		DXL_WriteByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, DISABLE);
	}
}

void set_motor_drive_mode(uint8_t mode)
{
	DXL_ReadByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, &mtr.torque_enable);

	if (mtr.torque_enable == ENABLE)
	{

	}
	else if (mtr.torque_enable == DISABLE)
	{
		switch(mode)
		{
		case OP_MODE_CURRENT:
			DXL_WriteByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, OP_MODE_CURRENT);
			break;
		case OP_MODE_VELOCITY:
			DXL_WriteByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, OP_MODE_VELOCITY);
			break;
		case OP_MODE_POSITION:
			DXL_WriteByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, OP_MODE_POSITION);
			break;
		}
		DXL_ReadByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, &mtr.operating_mode);
	}
}

void set_motor_position_limit(float extension_lim, float flexion_lim)
{
	int32_t extension_lim_i, flexion_lim_i;
	extension_lim_i = (int32_t)(extension_lim / C_PULSE_TO_DEG);
	flexion_lim_i = (int32_t)(flexion_lim / C_PULSE_TO_DEG);

	DXL_WriteDWord(&hdxl, mtr.id, ADDR_MIN_POSITION_LIMIT, flexion_lim_i);
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_MAX_POSITION_LIMIT, extension_lim_i);

	DXL_ReadDWord(&hdxl, mtr.id, ADDR_MIN_POSITION_LIMIT, &mtr.lower_pos_lim);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_MAX_POSITION_LIMIT, &mtr.upper_pos_lim);
}

void set_velocity_limit(float vel_lim)
{
	uint32_t target_vel;
	if (fabs(vel_lim) * 100 >= 80000.0)
	{
		target_vel = 80000;
	}
	else
	{
		target_vel = (uint32_t)fabs(vel_lim * 100.0);
	}
	DXL_WriteDWord(&hdxl, mtr.id, ADDR_VELOCITY_LIMIT, target_vel);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_VELOCITY_LIMIT, &mtr.velocity_limit);
}

void convert_values(void)
{
	ctr.pos_present = (float)mtr.present_position_pulse * C_PULSE_TO_DEG;
	ctr.current_present = (float)mtr.present_velocity * SCALE_PRESENT_VELOCITY;
	ctr.current_present = (float)mtr.present_current * SCALE_PRESENT_CURRENT;
}

void get_present_drive_info(void)
{
	DXL_ReadByte(&hdxl, mtr.id, ADDR_OPERATING_MODE, &mtr.operating_mode);
	DXL_ReadByte(&hdxl, mtr.id, ADDR_TORQUE_ENABLE, &mtr.torque_enable);
	DXL_ReadByte(&hdxl, mtr.id, ADDR_ERROR_CODE, &mtr.error_code);
	DXL_ReadWord(&hdxl, mtr.id, ADDR_PRESENT_CURRENT, &mtr.present_current);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_PRESENT_VELOCITY, &mtr.present_velocity);
	DXL_ReadDWord(&hdxl, mtr.id, ADDR_PRESENT_POSITION, &mtr.present_position_pulse);

	convert_values();
}

float get_assist_force(uint8_t assist_level)
{
	switch (assist_level)
	{
	case ASSIST_LEVEL_1:
		return 0.2f;
	case ASSIST_LEVEL_2:
		return 0.4f;
	case ASSIST_LEVEL_3:
		return 0.6f;
	case ASSIST_LEVEL_4:
		return 0.8f;
	case ASSIST_LEVEL_5:
		return 1.0f;
	case ASSIST_LEVEL_6:
		return 1.2f;
	case ASSIST_LEVEL_7:
		return 1.4f;
	case ASSIST_LEVEL_8:
		return 1.6f;
	case ASSIST_LEVEL_9:
		return 1.8f;
	case ASSIST_LEVEL_10:
		return 2.0f;
	case RESIST_LEVEL_1:
		return -0.2f;
	case RESIST_LEVEL_2:
		return -0.4f;
	case RESIST_LEVEL_3:
		return -0.6f;
	case RESIST_LEVEL_4:
		return -0.8f;
	case RESIST_LEVEL_5:
		return -1.0f;
	case RESIST_LEVEL_6:
		return -1.2f;
	case RESIST_LEVEL_7:
		return -1.4f;
	case RESIST_LEVEL_8:
		return -1.6f;
	case RESIST_LEVEL_9:
		return -1.8f;
	case RESIST_LEVEL_10:
		return -2.0f;
	default:
		return 0.0f; // ASSIST_NO_ASSIST / RESIST_NO_RESIST
	}
}

float get_spasm_threshold(uint8_t spasm_sensitivity)
{
	switch (spasm_sensitivity)
	{
	case SPASM_SENS_2KGF:
		return 2.0f;
	case SPASM_SENS_3KGF:
		return 3.0f;
	case SPASM_SENS_4KGF:
		return 4.0f;
	case SPASM_SENS_5KGF:
		return 5.0f;
	case SPASM_SENS_6_5KGF:
		return 6.5f;
	case SPASM_SENS_10KGF:
		return 10.0f;
	case SPASM_SENS_12KGF:
		return 12.0f;
	default:
		return 8.0f; // SPASM_SENS_8KGF
	}
}

float get_torque_from_current(void)
{

}

float get_force_from_pressure_sensor(void)
{
	prs.force_sum_upper_left += (float)prs.read_value[0];
	prs.force_sum_upper_right += (float)prs.read_value[1];
	prs.force_sum_lower_left += (float)prs.read_value[2];
	prs.force_sum_lower_right += (float)prs.read_value[3];

	prs.sample_cnt++;

	if (prs.sample_cnt == PRESSURE_SENSOR_SAMPLE_TH)
	{
		prs.sample_cnt = 0;
		prs.force_upper = (prs.force_sum_upper_left + prs.force_sum_upper_right) / 2.0 * C_PRESSURE_V_TO_KGF;			//[Yi-Yoo$20251015]_1 :
		prs.force_lower = (prs.force_sum_lower_left + prs.force_sum_lower_right) / 2.0 * C_PRESSURE_V_TO_KGF;			//[Yi-Yoo$20251015]_1 :
		prs.force_sum_upper_left = 0.0f;
		prs.force_sum_upper_right = 0.0f;
		prs.force_sum_lower_left = 0.0f;
		prs.force_sum_lower_right = 0.0f;
		prs.sample_cnt = 0;
	}
}

void update_switch_status(void)
{
	if(HAL_GPIO_ReadPin(Emergency_SW_GPIO_Port, Emergency_SW_Pin) == GPIO_PIN_SET)
	{
		sw.e_stop = TRUE;
	}
	else
	{
		sw.e_stop = FALSE;
	}

	if(HAL_GPIO_ReadPin(Limit_SW1_GPIO_Port, Limit_SW1_Pin) == GPIO_PIN_SET)
	{
		sw.lower_limit = TRUE;
	}
	else
	{
		sw.lower_limit = FALSE;
	}
}

void control_power_off(void)
{
	/*
	 * Torque: FALSE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: FALSE
	 */

	// Spasm detection
	// stretch foot pad to the end point
	// if limit switch pushed, then set motor speed to 0
	// release motor torque
}

// Response to INST_SYSTEM_INITIALIZE, if system power is off
void control_power_on(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: FALSE
	 */

	// Motor connection check

	// Motor error check
	// in case multi-turn error, clear motor encoder error

	// Stretch Foot pad to the end (command velocity)

	// Loop start
	// if spasm detected, then change mode to STATUS_SYSTEM_ERROR

	// Check motor position

	// if limit switch is pressed
		// stop motor
		// set motor position pulse offset

		// change mode to idle

}

// Response to INST_SYSTEM_INITIALIZE, if system power is on
void control_initialization(void)
{
	/*
	 * Torque: FALSE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: FALSE
	 */

	// Motor error check
	// in case multi-turn error, clear motor encoder error

	// if spasm detected, then change mode to STATUS_SYSTEM_ERROR

	// if rom information is saved, then
		// Stretch foot pad to the center of ROM

	// else stretch foot pad to the end point

	// check motor position
	// if motor arrived on target position
		// stop motor

		// change mode to idle
}

void control_system_error(void)
{
	/*
	 * Torque: FALSE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: FALSE
	 */

	// in case motor connection error release torque

	// else
		// if motor position is not on the center of ROM

			// if mode == STATUS_PASSIVE_TRAINING || STATUS_WARM_UP || STATUS_COOL_DOWN
				// sys.error_cool_down_flag = TRUE;


	// if sys.error_cool_down_flag == TRUE
		// then run cool_down_process
	// else
		// set target position to the center of ROM

	// if cool down process ended or foot pad on the center of ROM, then hold position

	if (sys.mode_prev != STATUS_SYSTEM_ERROR)
	{
		sys.mode_prev = STATUS_SYSTEM_ERROR;
		j_s.target_angle = INIT_ANGLE;
		j_s.direction = EXTENSION;
		j_s.speed_level = SPEED_80DEG_MIN;
		j_s.speed = get_speed_motor(j_s.speed_level);

		// set motor speed (CW)
		set_motor_speed(SPEED_35DEG_MIN, EXTENSION);
	}
	else
	{
		if (ctr.jog_flag == TRUE)
		{
			if (ctr.pos_present <= j_s.target_angle)
			{
				// set motor speed to 0
				set_motor_speed(SPEED_STOP, EXTENSION);
				reset_jog_status();
			}
		}
		else
		{
			; // wait for error recovery
		}
	}
}

void control_emergency_stop(void)
{
	/*
	 * Torque: FALSE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: FALSE
	 */

	// in this case, motor power is cut off
	if (sys.mode_prev != STATUS_EMERGENCY_STOP)
	{
		if (sw.e_stop == TRUE)
		{
			// motor power is cut off (H/W E-STOP)
			mtr.torque_enable = DISABLE;
		}
		else if (sw.e_stop == FALSE)
		{
			set_motor_torque(DISABLE);					//[Yi-Yoo$20251015]_1 : undefined parameter "DISABLE" - <cpm_parameters.h>
			// release motor torque (S/W E-STOP)
		}

		sys.mode_prev = STATUS_EMERGENCY_STOP;
	}
	else
	{
		if (mtr.torque_enable == ENABLE)
		{
			set_motor_torque(DISABLE);
		}
		; // wait for error recovery
	}

}

void control_idle(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: TRUE
	 * Spasm detection: TRUE
	 */

	// if spasm detected, then change mode to STATUS_SYSTEM_ERROR

	// hold position
	if (sys.mode_prev != STATUS_IDLE)				//[Yi-Yoo$20251015]_1 : structure name changed
	{
		sys.mode_prev = STATUS_IDLE;
		if (abs(ctr.pos_present - INIT_ANGLE) >= 1.0)
		{
			ctr.jog_flag = TRUE;
			j_s.target_angle = INIT_ANGLE;
			j_s.speed_level = SPEED_125DEG_MIN;

			if (ctr.pos_present >= INIT_ANGLE)
			{
				j_s.direction = EXTENSION;
			}
			else
			{
				j_s.direction = FLEXION;
			}
		}
		set_motor_speed(j_s.speed_level, j_s.direction);
		// if foot pad is not located on the initial point, then move foot pad to this position
	}
	else
	{
		// detect spasm
		detect_spasm();
		if (spasm.detect_flag == TRUE)
		{
			// release motor torque
			sys.mode = STATUS_SYSTEM_ERROR;
			sys.error_code = ERR_SPASM;					//[Yi-Yoo$20251015]_1 : struct name changed 20251020
		}
		else
		{
			if (ctr.jog_flag == TRUE)
			{
				if (j_s.direction == EXTENSION)
				{
					if (ctr.pos_present <= j_s.target_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, j_s.direction);
						ctr.jog_flag = FALSE;
					}
					else
					{
						;
					}
				}
				else if (j_s.direction == FLEXION)
				{
					if (ctr.pos_present >= j_s.target_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, j_s.direction);
						ctr.jog_flag = FALSE;
					}
					else
					{
						;
					}
				}
			}
			else if (ctr.jog_flag == FALSE)
			{
				if (mtr.present_velocity != 0)
				{
					set_motor_speed(SPEED_STOP, j_s.direction);
				}
				// Wait for command
			}
		}
		// hold torque
	}
}

void control_warm_up_biased_rom(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * Warm up process for biased ROM
	 *
	 * Options
	 * 1. Pause on end point
	 * 2. Comfort zone
	 */

	uint32_t cur_time = HAL_GetTick();

	if(sys.mode_prev != STATUS_WARM_UP)
	{
		if((ctr.pos_present <= wu_p.rom_extension) && (ctr.pos_present >= wu_p.rom_flexion))
		{
			wu_s.rom_extension_reached = TRUE;
			wu_s.rom_flexion_reached = TRUE;

			// Exit -- ROM = 0 deg
			sys.mode = wu_p.next_mode;
			reset_warm_up_status();
		}
		else if (ctr.pos_present >= wu_p.rom_flexion)
		{
			// EXTENSION
			sys.mode = STATUS_WARM_UP;
			wu_s.rom_flexion_reached = TRUE;
			wu_s.direction = EXTENSION;
			wu_s.wu_status = WU_STATUS_EXTENSION;
			float tmp_val = ctr.pos_present - WARM_UP_STEP_ANGLE;

			if (tmp_val <= wu_p.rom_extension)
			{
				wu_s.target_extension_angle = wu_p.rom_extension;
			}
			else
			{
				wu_s.target_extension_angle = tmp_val;
				wu_s.target_flexion_angle = ctr.pos_present;

				// set motor velocity;
				set_motor_speed(wu_p.speed_level, wu_s.direction);
			}
		}
		else
		{
			// FLEXION
			if (ctr.pos_present <= wu_p.rom_extension)
			{
				wu_s.rom_extension_reached = TRUE;
			}

			wu_s.direction = FLEXION;
			wu_s.wu_status = WU_STATUS_FLEXION;
			float tmp_val = ctr.pos_present + WARM_UP_STEP_ANGLE;

			if (tmp_val >= wu_p.rom_flexion)
			{
				wu_s.target_flexion_angle = wu_p.rom_flexion;
			}
			else
			{
				wu_s.target_flexion_angle = tmp_val;
			}

			wu_s.target_extension_angle = ctr.pos_present;

			// set motor velocity
			set_motor_speed(wu_p.speed_level, wu_s.direction);
		}
	}
	else
	{
		if (wu_s.pause == FALSE)
		{
			if (wu_s.process_end_flag == FALSE)
			{
				switch (wu_s.wu_status)
				{
				case WU_STATUS_EXTENSION:
					if (ctr.pos_present <= wu_s.target_extension_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, wu_s.direction);
						if (wu_s.target_extension_angle <= wu_p.rom_extension)
						{
							if (wu_s.rom_extension_reached == FALSE)
							{
								wu_s.rom_extension_reached = TRUE;
							}
						}
						if ((wu_s.rom_extension_reached == TRUE) && (wu_s.rom_flexion_reached == TRUE))
						{
							wu_s.process_end_flag = TRUE;
						}

						wu_s.direction = FLEXION;
						wu_s.direction_change_pause_start_time = 0;
						wu_s.wu_status = WU_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else
					{
						if (mtr.present_velocity == 0)
						{
							set_motor_speed(wu_p.speed_level, wu_s.direction);
						}
						; // Motor is on the way to wu_s.target_extension_angle
					}
					break;
				case WU_STATUS_FLEXION:
					if (ctr.pos_present >= wu_s.target_flexion_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, wu_s.direction);
						if (wu_s.target_flexion_angle <= wu_p.rom_flexion)
						{
							if (wu_s.rom_flexion_reached == FALSE)
							{
								wu_s.rom_flexion_reached = TRUE;
							}
						}

						wu_s.direction = EXTENSION;
						wu_s.direction_change_pause_start_time = 0;
						wu_s.wu_status = WU_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else
					{
						if (mtr.present_velocity == 0)
						{		
							set_motor_speed(wu_p.speed_level, wu_s.direction);
						}
						; // Motor is on the way to wu_s.target_flexion_angle
					}
					break;
				case WU_STATUS_DIRECTION_CHANGE_PAUSE:
					if (cur_time - wu_s.direction_change_pause_start_time >= DIRECTION_CHANGE_PAUSE_TIME)
					{
						if ((wu_s.rom_extension_reached == TRUE) && (wu_s.rom_flexion_reached == TRUE))
						{
							wu_s.process_end_flag = TRUE;
							wu_s.target_flexion_angle = wu_p.rom_center;

							set_motor_speed(wu_p.speed_level, wu_s.direction);
//							if (wu_s.direction == FLEXION)
//							{
//
//								; // set motor velocity (CCW)
//							}
//							else if (wu_s.direction == EXTENSION)
//							{
//								; // set motor velocity (CW)
//							}

						}
						else
						{
							if (wu_s.direction == FLEXION)
							{
								wu_s.wu_status = WU_STATUS_FLEXION;
								float tmp_val = wu_s.target_flexion_angle + WARM_UP_STEP_ANGLE;
								if (tmp_val >= wu_p.rom_flexion)
								{
									wu_s.target_flexion_angle = wu_p.rom_flexion;
								}
								else
								{
									wu_s.target_flexion_angle = tmp_val;
								}
								set_motor_speed(wu_p.speed_level, wu_s.direction);
								// Set motor velocity (CCW)
							}
							else if (wu_s.direction == EXTENSION)
							{
								wu_s.wu_status = WU_STATUS_EXTENSION;
								float tmp_val = wu_s.target_extension_angle - WARM_UP_STEP_ANGLE;
								if (tmp_val <= wu_p.rom_extension)
								{
									wu_s.target_extension_angle = wu_p.rom_extension;
								}
								else
								{
									wu_s.target_extension_angle = tmp_val;
								}
								// set motor velocity (CW)
								set_motor_speed(wu_p.speed_level, wu_s.direction);
							}
						}
					}
					else
					{
						if (mtr.present_velocity != 0)
						{
							set_motor_speed(SPEED_STOP, wu_s.direction);
						}
						; // still on pause
					}
					break;
				}
			}
			else
			{
				// End of process
				// Rotate motor to the center of ROM
				if (wu_s.direction == FLEXION)
				{
					if (ctr.pos_present >= wu_p.rom_flexion)
					{
						// set motor speed to 0
						set_motor_speed(SPEED_STOP, wu_s.direction);
						sys.mode = wu_p.next_mode;
						reset_warm_up_status();
					}
					else
					{
						if (mtr.present_velocity == 0)
						{
							set_motor_speed(wu_p.speed_level, wu_s.direction);
						}
						; // Motor is on the way to wu_s.target_flexion_angle
					}
				}
				else if (wu_s.direction == EXTENSION)
				{
					if (ctr.pos_present <= wu_p.rom_extension)
					{
						// set motor speed to 0
						set_motor_speed(SPEED_STOP, wu_s.direction);
						sys.mode = wu_p.next_mode;
						reset_warm_up_status();
					}
					else
					{
						if (mtr.present_velocity == 0)
						{
							set_motor_speed(wu_p.speed_level, wu_s.direction);
						}
						; // Motor is on the way to wu_s.target_extension_angle
					}
				}
			}
		}
		else
		{
			if (mtr.present_velocity != 0)
			{
				set_motor_speed(SPEED_STOP, wu_s.direction);
			}
			;// pause flag is on
		}
	}
}

void control_warm_up(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * Options
	 * 1. Pause on end point
	 * 2. Comfort zone
	 *
	 * on idle position, foot-pad locates always on 10 deg
	 */

	uint32_t cur_time = HAL_GetTick();

	if(sys.mode_prev != STATUS_WARM_UP)
	{
		// Initial position : 10 deg
		sys.mode = STATUS_WARM_UP;
		wu_s.direction = FLEXION;
		wu_s.wu_status = WU_STATUS_FLEXION;
		float tmp_val = 10.0 + WARM_UP_STEP_ANGLE;					//[Yi-Yoo$20251015]_1 : parameter name mismatch 20251020
		if (tmp_val >= wu_p.rom_flexion)
		{
			wu_s.target_flexion_angle = wu_p.rom_flexion;
		}
		else
		{
			wu_s.target_flexion_angle = tmp_val;
		}
		set_motor_speed(wu_p.speed_level, wu_s.direction);
	}
	else
	{
		if (wu_s.pause == FALSE)
		{
			switch (wu_s.wu_status)
			{
			case WU_STATUS_EXTENSION:
				if (ctr.pos_present <= wu_p.rom_extension)
				{
					// set motor velocity to 0
					set_motor_speed(SPEED_STOP, wu_s.direction);
					wu_s.direction = FLEXION;
					wu_s.direction_change_pause_start_time = 0;
					wu_s.wu_status = WU_STATUS_DIRECTION_CHANGE_PAUSE;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(wu_p.speed_level, wu_s.direction);
					}
					; // Motor is on the way to wu_s.target_extension_angle
				}
				break;
			case WU_STATUS_FLEXION:
				if (ctr.pos_present >= wu_s.target_flexion_angle)
				{
					// set motor velocity to 0
					set_motor_speed(SPEED_STOP, wu_s.direction);
					if (wu_s.target_flexion_angle <= wu_p.rom_flexion)
					{
						if (wu_s.rom_flexion_reached == FALSE)
						{
							wu_s.rom_flexion_reached = TRUE;
						}
					}

					wu_s.direction = EXTENSION;
					wu_s.direction_change_pause_start_time = 0;
					wu_s.wu_status = WU_STATUS_DIRECTION_CHANGE_PAUSE;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(wu_p.speed_level, wu_s.direction);
					}
					; // Motor is on the way to wu_s.target_flexion_angle
				}
				break;

			case WU_STATUS_DIRECTION_CHANGE_PAUSE:
				if (cur_time - wu_s.direction_change_pause_start_time >= DIRECTION_CHANGE_PAUSE_TIME)
				{
					if (wu_s.rom_flexion_reached == TRUE)
					{
						sys.mode = wu_p.next_mode;
						reset_warm_up_status();
					}
					else
					{
						if (wu_s.direction == FLEXION)
						{
							wu_s.wu_status = WU_STATUS_FLEXION;
							float tmp_val = wu_s.target_flexion_angle + WARM_UP_STEP_ANGLE;
							if (tmp_val >= wu_p.rom_flexion)
							{
								wu_s.target_flexion_angle = wu_p.rom_flexion;
							}
							else
							{
								wu_s.target_flexion_angle = tmp_val;
							}
						}
						else if (wu_s.direction == EXTENSION)
						{
							wu_s.wu_status = WU_STATUS_EXTENSION;
							float tmp_val = wu_s.target_extension_angle - WARM_UP_STEP_ANGLE;
							if (tmp_val <= wu_p.rom_extension)
							{
								wu_s.target_extension_angle = wu_p.rom_extension;
							}
							else
							{
								wu_s.target_extension_angle = tmp_val;
							}
						}
					}
					//rotate motor to wu_s.target_extension_angle
					set_motor_speed(wu_p.speed_level, wu_s.direction);
				}
				else
				{
					if (mtr.present_velocity != 0)
					{
						set_motor_speed(SPEED_STOP, wu_s.direction);
					}
					; // still on pause
				}
				break;
			}
		}
		else
		{
			if (mtr.present_velocity != 0)
			{
				set_motor_speed(SPEED_STOP, wu_s.direction);
			}
			;// pause flag is on
		}
	}
}

void control_cool_down_biased_rom(void)
{
	/*
	 * Torque: FALSE (Wait for start signal)
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * Cool down process for biased ROM
	 *
	 * Options
	 * 1. Pause on end point
	 * 2. Comfort zone
	 */

	// To do: error cool down

	uint32_t cur_time = HAL_GetTick();

	if (sys.mode_prev != STATUS_COOL_DOWN)
	{
		sys.mode_prev = STATUS_COOL_DOWN;

		if (cd_s.direction == FLEXION)
		{
			float tmp_val = cd_p.rom_flexion - WARM_UP_STEP_ANGLE;
			if (tmp_val <= cd_p.rom_center)
			{
				cd_s.target_flexion_angle = cd_p.rom_center;
			}
			else
			{
				cd_s.target_flexion_angle = tmp_val;
			}
			cd_s.cd_status = CD_STATUS_FLEXION;

			// set motor speed (CCW)
			set_motor_speed(cd_p.speed_level, cd_s.direction);
		}
		else if (cd_s.direction == EXTENSION)
		{
			float tmp_val = cd_p.rom_extension + WARM_UP_STEP_ANGLE;
			if (tmp_val >= cd_p.rom_center)
			{
				cd_s.target_extension_angle = cd_p.rom_center;
			}
			else
			{
				cd_s.target_extension_angle = tmp_val;
			}
			cd_s.cd_status = CD_STATUS_EXTENSION;

			//set motor speed (CW)
			set_motor_speed(cd_p.speed_level, cd_s.direction);
		}

		if ((ctr.pos_present <= cd_p.rom_extension) && (ctr.pos_present >= cd_p.rom_flexion))
		{
//			cd_s.rom_extension_reached = TRUE;				//[Yi-Yoo$20251015]_1 : deprecated 20251020
//			cd_s.rom_flexion_reached = TRUE;				//[Yi-Yoo$20251015]_1 : deprecated 20251020

			sys.mode = cd_p.next_mode;
			reset_cool_down_status();
			return;
		}
//		else if (ctr.pos_present >= cd_p.rom_flexion)
//		{
//			cd_s.direction = EXTENSION;
//			cd_s.cd_status = CD_STATUS_EXTENSION;
//
//			float tmp_val = ctr.pos_present - WARM_UP_STEP_ANGLE;
//			if (tmp_val <= cd_p.rom_extension + 10.0)
//			{
//				cd_s.target_extension_angle = cd_p.rom_extension + 10.0;
//			}
//			else
//			{
//				cd_s.target_extension_angle = tmp_val;
//			}
//		}
	}
	else
	{
		if (cd_s.pause == FALSE)
		{
			if (cd_s.process_end_flag == FALSE)
			{
				switch (cd_s.cd_status)
				{
				case CD_STATUS_FLEXION:
					if (ctr.pos_present >= cd_s.target_flexion_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, cd_s.direction);
						cd_s.direction = EXTENSION;
						cd_s.direction_change_pause_start_time = cur_time;
						cd_s.cd_status = CD_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else
					{
						if (mtr.present_velocity == 0)
						{
							set_motor_speed(cd_p.speed_level, cd_s.direction);
						}
						; // motor is on the way to cd_s.target_flexion_angle
					}
					break;

				case CD_STATUS_EXTENSION:
					if (ctr.pos_present <= cd_s.target_extension_angle)
					{
						// set motor velocity to 0
						set_motor_speed(SPEED_STOP, cd_s.direction);
						cd_s.direction = FLEXION;
						cd_s.direction_change_pause_start_time = cur_time;
						cd_s.cd_status = CD_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else
					{
						if (mtr.present_velocity == 0)
						{
							set_motor_speed(cd_p.speed_level, cd_s.direction);
						}
						; // motor is on the way to cd_s.target_extension_angle
					}
					break;

				case CD_STATUS_DIRECTION_CHANGE_PAUSE:
					if (cur_time - cd_s.direction_change_pause_start_time >= DIRECTION_CHANGE_PAUSE_TIME)
					{
						cd_s.direction_change_pause_start_time = 0;

						if ((cd_s.target_extension_angle == cd_p.rom_center) && (cd_s.target_flexion_angle == cd_p.rom_center))
						{
							cd_s.process_end_flag = TRUE;
						}
						else
						{
							float tmp_val;
							if (cd_s.direction == FLEXION)
							{
								tmp_val = cd_s.target_flexion_angle - WARM_UP_STEP_ANGLE;
								if (tmp_val <= cd_p.rom_center)
								{
									cd_s.target_flexion_angle = cd_p.rom_center;
								}
								else
								{
									cd_s.target_flexion_angle = tmp_val;
								}

								cd_s.cd_status = CD_STATUS_FLEXION;
								// set motor velocity (CCW)
								set_motor_speed(cd_p.speed_level, cd_s.direction);
							}
							else if (cd_s.direction == EXTENSION)
							{
								tmp_val = cd_s.target_extension_angle + WARM_UP_STEP_ANGLE;
								if (tmp_val >= cd_p.rom_center)
								{
									cd_s.target_extension_angle = cd_p.rom_center;
								}
								else
								{
									cd_s.target_extension_angle = tmp_val;
								}
								cd_s.cd_status = CD_STATUS_EXTENSION;
								// set motor velocity (CW)
								set_motor_speed(cd_p.speed_level, cd_s.direction);
							}
						}
					}
					else
					{
						if (mtr.present_velocity != 0)
						{
							set_motor_speed(SPEED_STOP, cd_s.direction);
						}
						; // still on pause (direction change
					}
					break;
				}
			}
			else if (cd_s.process_end_flag == TRUE)
			{
				// set speed to 0
				set_motor_speed(SPEED_STOP, cd_s.direction);
				sys.mode = cd_p.next_mode;
				reset_cool_down_status();
			}
		}
		else if (cd_s.pause == TRUE)
		{
			// if motor speed is not 0, then set motor velocity to 0
			if (mtr.present_velocity != 0)
			{
				set_motor_speed(SPEED_STOP, cd_s.direction);
			}
			; // wait for resume signal;
		}
	}
}

void control_cool_down(void)
{
	/*
	 * Torque: FALSE (Wait for start signal)
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * Options
	 * 1. Pause on end point
	 * 2. Comfort zone
	 */

	// To do: error cool down

	uint32_t cur_time = HAL_GetTick();

	if (sys.mode_prev != STATUS_COOL_DOWN)
	{
		sys.mode_prev = STATUS_COOL_DOWN;

		if (cd_s.direction == FLEXION)
		{
			float tmp_val = cd_p.rom_flexion - WARM_UP_STEP_ANGLE;
			if (tmp_val <= cd_p.rom_extension + 10.0)
			{
				cd_s.target_flexion_angle = cd_p.rom_extension + 10.0;
			}
			else
			{
				cd_s.target_flexion_angle = tmp_val;
			}
			cd_s.cd_status = CD_STATUS_FLEXION;

			// set motor speed (CCW)
			set_motor_speed(cd_p.speed_level, cd_s.direction);
		}
		else if (cd_s.direction == EXTENSION)
		{
			cd_s.target_extension_angle = cd_p.rom_extension + 10.0;
			cd_s.cd_status = CD_STATUS_EXTENSION;

			//set motor speed (CW)
			set_motor_speed(cd_p.speed_level, cd_s.direction);
		}
	}
	else
	{
		if (cd_s.pause == FALSE)
		{
			switch (cd_s.cd_status)
			{
			case CD_STATUS_FLEXION:
				if (ctr.pos_present >= cd_s.target_flexion_angle)
				{
					// set motor speed to 0
					set_motor_speed(SPEED_STOP, cd_s.direction);
					cd_s.direction = EXTENSION;
					cd_s.direction_change_pause_start_time = cur_time;
					cd_s.cd_status = CD_STATUS_DIRECTION_CHANGE_PAUSE;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(cd_p.speed_level, cd_s.direction);
					}
					; // motor is on the way to cd_s.target_flexion_angle
				}
				break;

			case CD_STATUS_EXTENSION:
				if (ctr.pos_present <= cd_s.target_extension_angle)
				{
					// set motor speed to 0
					set_motor_speed(SPEED_STOP, cd_s.direction);
					cd_s.direction = FLEXION;
					cd_s.direction_change_pause_start_time = cur_time;
					cd_s.cd_status = CD_STATUS_DIRECTION_CHANGE_PAUSE;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(cd_p.speed_level, cd_s.direction);
					}
					; // motor is on the way to cd_s.target_extension_angle
				}
				break;

			case CD_STATUS_DIRECTION_CHANGE_PAUSE:
				if (cur_time - cd_s.direction_change_pause_start_time >= DIRECTION_CHANGE_PAUSE_TIME)
				{
					cd_s.direction_change_pause_start_time = 0;

					float tmp_val;
					if (cd_s.direction == FLEXION)
					{
						tmp_val = cd_s.target_flexion_angle - WARM_UP_STEP_ANGLE;
						if (tmp_val <= cd_p.rom_extension + 10.0)
						{
							sys.mode = cd_p.next_mode;
							reset_cool_down_status();
						}
						else
						{
							cd_s.target_flexion_angle = tmp_val;
							cd_s.cd_status = CD_STATUS_FLEXION;
						}
						// set motor velocity (CCW)
						set_motor_speed(cd_p.speed_level, cd_s.direction);
					}
					else if (cd_s.direction == EXTENSION)
					{
						tmp_val = cd_s.target_extension_angle + WARM_UP_STEP_ANGLE;
						if (tmp_val >= cd_p.rom_center)
						{
							cd_s.target_extension_angle = cd_p.rom_center;
						}
						else
						{
							cd_s.target_extension_angle = tmp_val;
						}
						cd_s.cd_status = CD_STATUS_EXTENSION;
						// set motor velocity (CW)
						set_motor_speed(cd_p.speed_level, cd_s.direction);
					}
				}
				else
				{
					if (mtr.present_velocity != 0)
					{
						set_motor_speed(SPEED_STOP, cd_s.direction);
					}
					; // still on pause (direction change)
				}
				break;
			}
		}
		else if (cd_s.pause == TRUE)
		{
			// if motor speed is not 0, then set motor velocity to 0
			if (mtr.present_velocity != 0)
			{
				set_motor_speed(SPEED_STOP, cd_s.direction);
			}
			; // wait for resume signal;
		}
	}
}

uint8_t check_training_timeout(uint32_t cur_time)
{
	if (cur_time - tr_s.training_start_time >= tr_p.timeout)
	{
		return TRUE;
	}
	else
	{
		return FALSE;
	}
}

void control_passive_training(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * Options
	 * 1. Pause on end point
	 * 2. Oscilation
	 * 3. Comfort zone
	 */
	// warm up process is already done
	// spasm_detection here

	uint32_t cur_time = HAL_GetTick();
	uint8_t end_of_training = check_training_timeout(cur_time);

	if(sys.mode_prev != STATUS_PASSIVE_TRAINING)
	{
		// set training parameters
		sys.mode_prev = STATUS_PASSIVE_TRAINING;
		tr_s.mode = STATUS_PASSIVE_TRAINING;
		tr_s.direction = wu_s.direction;
		tr_s.training_start_time = cur_time;

		if (ctr.pos_present <= tr_p.rom_extension)
		{
			tr_s.direction = FLEXION;
			tr_s.target_angle = tr_p.rom_flexion;
			tr_s.tr_status = TR_STATUS_FLEXION;
			// set motor velocity (CCW)
			set_motor_speed(tr_p.speed_level, tr_s.direction);
		}
		else if (ctr.pos_present >= tr_p.rom_flexion)
		{
			tr_s.direction = EXTENSION;
			tr_s.target_angle = tr_p.rom_extension;
			tr_s.tr_status = TR_STATUS_EXTENSION;
			// set motor velocity (CW)
			set_motor_speed(tr_p.speed_level, tr_s.direction);
		}
		else
		{
			if (tr_s.direction == FLEXION)
			{
				tr_s.target_angle = tr_p.rom_flexion;					//[Yi-Yoo$20251015]_1 : typo 20251020
				tr_s.tr_status = TR_STATUS_FLEXION;
				// set motor velocity (CCW)
				set_motor_speed(tr_p.speed_level, tr_s.direction);
			}
			else if (tr_s.direction == EXTENSION)
			{
				tr_s.target_angle = tr_p.rom_extension;
				tr_s.tr_status = TR_STATUS_EXTENSION;
				// set motor velocity (CW)
				set_motor_speed(tr_p.speed_level, tr_s.direction);
			}
		}
	}
	else
	{
		if (tr_s.pause_flag == FALSE)
		{
			switch(tr_s.tr_status)
			{
			case TR_STATUS_FLEXION:
				if (ctr.pos_present >= tr_s.target_angle)
				{
					// set motor velocity to 0
					set_motor_speed(SPEED_STOP, tr_s.direction);
					if (tr_p.oscilation_enable == TRUE)					//[Yi-Yoo$20251015]_1 : 20251020
					{	
						tr_s.oscilation_flag = TRUE;
						tr_s.oscilation_location = FLEXION;
						tr_s.direction_change_pause_start_time = cur_time;
						tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else if (tr_p.oscilation_enable == FALSE)			//[Yi-Yoo$20251015]_1 : typo 20251020
					{
						if (tr_p.pause_on_end_enable == TRUE)
						{
							tr_s.pause_on_end_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_PAUSE_ON_END;
						}
						else if (tr_p.pause_on_end_enable == FALSE)
						{
							tr_s.direction_change_pause_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
						}
					}

					tr_s.direction = EXTENSION;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(tr_p.speed_level, tr_s.direction);
					}
				}
				break;

			case TR_STATUS_EXTENSION:
				if (ctr.pos_present <= tr_s.target_angle)
				{
					// set motor velocity to 0
					set_motor_speed(SPEED_STOP, tr_s.direction);
					if (tr_p.oscilation_enable == TRUE)						//[Yi-Yoo$20251015]_1 : typo 20251020
					{
						tr_s.oscilation_flag = TRUE;
						tr_s.oscilation_location = EXTENSION;
						tr_s.direction_change_pause_start_time = cur_time;
						tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
					}
					else if (tr_p.oscilation_enable == FALSE)					//[Yi-Yoo$20251015]_1 :  typo 20251020
					{
						if (tr_p.pause_on_end_enable == TRUE)
						{
							tr_s.pause_on_end_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_PAUSE_ON_END;
						}
						else if (tr_p.pause_on_end_enable == FALSE)
						{
							tr_s.direction_change_pause_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
						}
					}
					tr_s.direction = FLEXION;
				}
				else
				{
					if (mtr.present_velocity == 0)
					{
						set_motor_speed(tr_p.speed_level, tr_s.direction);
					}
				}
				break;

			case TR_STATUS_DIRECTION_CHANGE_PAUSE:
				if (cur_time - tr_s.direction_change_pause_start_time >= DIRECTION_CHANGE_PAUSE_TIME)
				{
					tr_s.direction_change_pause_start_time = 0;
					if (tr_s.direction == FLEXION)
					{
						if (tr_s.oscilation_flag == TRUE)
						{
							tr_s.tr_status = TR_STATUS_OSCILATION;
							if (tr_s.oscilation_location == FLEXION)
							{
								tr_s.target_angle = tr_p.rom_flexion;
							}
							else if (tr_s.oscilation_location == EXTENSION)
							{
								tr_s.target_angle = tr_p.rom_extension - OSCILATION_RANGE;
							}
							set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
						}
						else if (tr_s.oscilation_flag == FALSE)
						{
							if (end_of_training == FALSE)
							{
								tr_s.tr_status = TR_STATUS_FLEXION;
								tr_s.target_angle = tr_p.rom_flexion;
							}
							else if (end_of_training == TRUE)
							{
//								tr_s.status = TR_STATUS_COOL_DOWN;
//								float tmp_val = tr_p.rom_flexion - WARM_UP_STEP_ANGLE;
//								if (tmp_val >= tr_p.rom_flexion)
//								{
//									tr_s.target_angle = tr_p.rom_flexion;
//								}
//								else
//								{
//									tr_s.target_angle = tmp_val;
//								}
								sys.mode = STATUS_COOL_DOWN;
								reset_training_status();
								return;
							}
							// set motor velocity (CCW)
							set_motor_speed(tr_p.speed_level, tr_s.direction);
						}

					}
					else if (tr_s.direction == EXTENSION)
					{
						if (tr_s.oscilation_flag == TRUE)
						{
							tr_s.tr_status = TR_STATUS_OSCILATION;
							if (tr_s.oscilation_location == FLEXION)			//[Yi-Yoo$20251015]_1 : typo 20251020
							{
								tr_s.target_angle = tr_p.rom_flexion - OSCILATION_RANGE;
							}
							else if (tr_s.oscilation_location == EXTENSION)
							{
								tr_s.target_angle = tr_p.rom_extension;
							}
							tr_s.target_angle = tr_p.rom_flexion - OSCILATION_RANGE;
							set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
						}
						else if (tr_s.oscilation_flag == FALSE)
						{
							if (end_of_training == FALSE)
							{
								tr_s.tr_status = TR_STATUS_EXTENSION;
								tr_s.target_angle = tr_p.rom_extension;
							}
							else if (end_of_training == TRUE)
							{
//								tr_s.tr_status = TR_STATUS_COOL_DOWN;
//								float tmp_val = tr_p.rom_extension + WARM_UP_STEP_ANGLE;
//								if (tmp_val <= tr_p.rom_extension)
//								{
//									tr_s.target_angle = tr_p.rom_extension;
//								}
//								else
//								{
//									tr_s.target_angle = tmp_val;
//								}
								sys.mode = STATUS_COOL_DOWN;
								reset_training_status();
								return;
							}
							// set motor velocity (CW)
							set_motor_speed(tr_p.speed_level, tr_s.direction);
						}
					}
				}
				break;

			case TR_STATUS_OSCILATION:
				if (tr_s.oscilation_location == FLEXION)
				{
					if (tr_s.direction == FLEXION)
					{
						if (ctr.pos_present >= tr_p.rom_flexion)
						{
							// set motor velocity to 0
							set_motor_speed(SPEED_STOP, tr_s.direction);
							tr_s.direction = EXTENSION;
							tr_s.oscilation_cnt++;
							if (tr_s.oscilation_cnt == OSCILATION_CNT)
							{
								// exit oscilation
								tr_s.oscilation_cnt = 0;
								tr_s.oscilation_flag = FALSE;
								if (tr_p.pause_on_end_enable == TRUE)
								{
									tr_s.tr_status = TR_STATUS_PAUSE_ON_END;
									tr_s.pause_on_end_start_time = cur_time;
								}
								else if (tr_p.pause_on_end_enable == FALSE)
								{
									tr_s.direction_change_pause_start_time = cur_time;
									tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
								}
							}
							else
							{
								tr_s.direction_change_pause_start_time = cur_time;
								tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
							}
						}
						else
						{
							if (mtr.present_velocity == 0)
							{
								set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
							}
							; // motor is on the way to target angle
						}
					}
					else if (tr_s.direction == EXTENSION)
					{
						if (ctr.pos_present <= tr_s.target_angle) // target_angle = rom_extension - oscilation_range
						{
							// set motor velocity to 0
							set_motor_speed(SPEED_STOP, tr_s.direction);
							tr_s.direction = FLEXION;
							tr_s.direction_change_pause_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
						}
						else
						{
							if (mtr.present_velocity == 0)
							{
								set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
							}
							; // motor is on the way to target angle
						}
					}
				}
				else if (tr_s.oscilation_location == EXTENSION)
				{
					if (tr_s.direction == FLEXION)
					{
						if (ctr.pos_present >= tr_s.target_angle)
						{
							// set motor velocity to 0
							set_motor_speed(SPEED_STOP, tr_s.direction);
							tr_s.direction = EXTENSION;
							tr_s.direction_change_pause_start_time = cur_time;
							tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
						}
					}
					else if (tr_s.direction == EXTENSION)
					{
						if (ctr.pos_present <= tr_p.rom_extension)
						{
							set_motor_speed(SPEED_STOP, tr_s.direction);
							tr_s.direction = FLEXION;
							tr_s.oscilation_cnt++;

							if (tr_s.oscilation_cnt == OSCILATION_CNT)
							{
								tr_s.oscilation_cnt = 0;
								tr_s.oscilation_flag = FALSE;
								if (tr_p.pause_on_end_enable == TRUE)
								{
									tr_s.tr_status = TR_STATUS_PAUSE_ON_END;
									tr_s.pause_on_end_start_time = cur_time;
								}
								else if (tr_p.pause_on_end_enable == FALSE)
								{
									tr_s.direction_change_pause_start_time = cur_time;
									tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
								}
							}
							else
							{
								tr_s.direction_change_pause_start_time = cur_time;
								tr_s.tr_status = TR_STATUS_DIRECTION_CHANGE_PAUSE;
							}
						}
						else
						{
							if (mtr.present_velocity == 0)
							{
								set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
							}
							; // motor is on the way to target angle
						}
					}
				}

			case TR_STATUS_PAUSE_ON_END:
				if (cur_time - tr_s.pause_on_end_start_time >= tr_p.pause_on_end_duration)
				{
					if (tr_s.oscilation_flag == TRUE)
					{
						if (tr_s.direction == FLEXION)
						{
							if (tr_s.oscilation_location == FLEXION)
							{
								tr_s.target_angle = tr_p.rom_flexion;
							}
							else if (tr_s.oscilation_location == EXTENSION)
							{
								tr_s.target_angle = tr_p.rom_extension + 10.0;
							}
						}
						else if (tr_s.direction == EXTENSION)
						{
							if (tr_s.oscilation_location == FLEXION)
							{
								tr_s.target_angle = tr_p.rom_flexion - 10.0;
							}
							else if (tr_s.oscilation_location == EXTENSION)
							{
								tr_s.target_angle = tr_p.rom_extension;
							}
						}
						tr_s.tr_status = TR_STATUS_OSCILATION;
						set_motor_speed(tr_p.oscilation_speed_level, tr_s.direction);
					}
					else if (tr_s.oscilation_flag == FALSE)
					{
						if (tr_s.direction == FLEXION)
						{
							tr_s.tr_status = TR_STATUS_FLEXION;
							tr_s.target_angle = tr_p.rom_flexion;
						}
						else if (tr_s.direction == EXTENSION)
						{
							tr_s.tr_status = TR_STATUS_EXTENSION;
							tr_s.target_angle = tr_p.rom_extension;
						}

						// rotate motor to tr_s.target_angle
						set_motor_speed(tr_p.speed_level, tr_s.direction);
					}
				}
				else
				{
					if (mtr.present_velocity != 0)
					{
						set_motor_speed(SPEED_STOP, tr_s.direction);
					}
				}
			}
		}
		else if (tr_s.pause_flag == TRUE)
		{
			// if motor speed is not 0, then set motor velocity to 0
			if (mtr.present_velocity != 0)
			{
				set_motor_speed(SPEED_STOP, tr_s.direction);
			}
			if (tr_s.pause_start_time == 0){
				tr_s.pause_start_time = cur_time;
			}
		}
	}
}

void control_active_training(void)
{
	/*
	 * Torque: TRUE
	 * Force feedback: FALSE
	 * Jogging: FALSE
	 * Spasm detection: TRUE
	 *
	 * options
	 * 1. Pause on end point
	 * 2. Oscilation
	 * 3. Comfort zone
	 */

	uint8_t cur_time = HAL_GetTick();
	uint8_t end_of_training = check_training_timeout(cur_time);

	if (sys.mode_prev != STATUS_ACTIVE_TRAINING)
	{
		sys.mode_prev = STATUS_ACTIVE_TRAINING;
	}
	else
	{
		if(tr_s.pause_flag == FALSE)
		{
			if(end_of_training == FALSE)
			{
				// Get force data
				if(prs.force_upper >= EXTENSION_FORCE_DETECTION_THRESH) // force in extension direction
				{
					// Compute assist/resist_force
					// total_force = assist/resist_force + prs.force_upper
					// convert total_force to motor velocity
					// set motor velocity
					;
				}
				else if(prs.force_lower >= FLEXION_FORCE_DETECTION_THRESH) // force in flexion direction
				{
					// Compute assist/resist_force
					// total_force = assist/resist_force + prs.force_lower
					// convert total_force to motor velocity
					// set motor velocity
					;
				}
			}
			else if(end_of_training == TRUE)
			{
				// set motor velocity to 0
				sys.mode = STATUS_COOL_DOWN;
				reset_training_status();
			}

		}
		else if(tr_s.pause_flag == TRUE)
		{
			if(ctr.velocity != 0.0)
			{
				// set motor velocity to 0
			}
		}
	}
}

void control_assessment(void)
{
	/*
	 * initial status: pause
	 * -> set mode first
	 * -> resume cmd
	 * -> if on range measuring, jog enabled
	 * -> if on torque measuring, jog disabled
	 */
	if (sys.mode_prev != STATUS_ASSESSMENT)
	{
		sys.mode_prev = STATUS_ASSESSMENT;
	}
	else
	{
		if (as_s.pause == FALSE)
		{
			switch(as_s.as_mode)
			{
			case ASSESS_RANGE:
				if (as_s.jog_enabled == DISABLE)
				{
					as_s.jog_enabled = 	ENABLE;
				}

				if (ctr.jog_flag == TRUE)
				{
					if (mtr.present_velocity == 0)
					{
						//set motor speed (SPEED_35DEG_MIN) with j_s.direction
						set_motor_speed(SPEED_35DEG_MIN, j_s.direction);
					}
					if (j_s.direction == FLEXION)
					{
						if (ctr.pos_present >= j_s.target_angle)
						{
							// set motor speed to 0
							set_motor_speed(SPEED_STOP, j_s.direction);
							ctr.jog_flag = FALSE;
							reset_jog_status();
						}
					}
					else if (j_s.direction == EXTENSION)
					{
						if (ctr.pos_present <= j_s.target_angle)
						{
							// set motor speed to 0
							set_motor_speed(SPEED_STOP, j_s.direction);
							ctr.jog_flag = FALSE;
							reset_jog_status();
						}
					}
				}
				else
				{
					if (mtr.present_velocity != 0)
					{
						set_motor_speed(SPEED_STOP, j_s.direction);
					}
					; // Wait for command
				}
				break;

			case ASSESS_TORQUR:
				// set motor speed to 0
				// read motor current data and convert to torque
				break;
			case ASSESS_ACTIVE_RANGE:
				// enable active mode
				//
				break;
			}
		}
		else if (as_s.pause == TRUE)						//[Yi-Yoo$20251015]_1 : undefined struct member 20251020
		{
			if (as_s.jog_enabled == DISABLE)
			{
				as_s.jog_enabled = ENABLE;
			}

			if (ctr.jog_flag == TRUE)
			{
				if (mtr.present_velocity == 0)
				{
					//set motor speed (SPEED_35DEG_MIN) with j_s.direction
					set_motor_speed(SPEED_35DEG_MIN, j_s.direction);
				}
				if (j_s.direction == FLEXION)
				{
					if (ctr.pos_present >= j_s.target_angle)
					{
						// set motor speed to 0
						set_motor_speed(SPEED_STOP, j_s.direction);
						ctr.jog_flag = FALSE;
						reset_jog_status();
					}
				}
				else if (j_s.direction == EXTENSION)
				{
					if (ctr.pos_present <= j_s.target_angle)
					{
						// set motor speed to 0
						set_motor_speed(SPEED_STOP, j_s.direction);
						ctr.jog_flag = FALSE;
						reset_jog_status();
					}
				}
			}
			else
			{
				if (mtr.present_velocity != 0)
				{
					set_motor_speed(SPEED_STOP, j_s.direction);
				}
				; // Wait for command
			}
		}
	}
}

void control_cancel_action(void)
{
	// sys.cancel_action_flag == TRUE (by communication packet parsing)
	uint32_t cur_time = HAL_GetTick();

	if (mtr.present_velocity != 0)
	{
		set_motor_speed(SPEED_STOP, EXTENSION);
	}

	if (sys.mode_prev == STATUS_PASSIVE_TRAINING)
	{
		sys.mode_prev = STATUS_CANCEL_ACTION;
		sys.cancel_action_cool_down_flag = TRUE;
		sys.cancel_action_stop_time = cur_time;

		cd_p.next_mode = STATUS_IDLE;
		cd_s.pause_enabled = FALSE;
	}
	else if (sys.mode_prev == STATUS_WARM_UP)
	{
		sys.mode_prev = STATUS_CANCEL_ACTION;
		sys.cancel_action_cool_down_flag = TRUE;
		sys.cancel_action_stop_time = cur_time;

		reset_cool_down_status();
		cd_p.speed_level = wu_p.speed_level;
		cd_p.next_mode = STATUS_IDLE;
		cd_p.rom_center = ctr.rom_center;
		cd_p.rom_extension = wu_s.target_extension_angle;
		cd_p.rom_flexion = wu_s.target_flexion_angle;
		cd_p.speed = wu_p.speed;
		cd_p.comfort_zone_enable = FALSE;

		cd_s.pause_enabled = FALSE;

		if (wu_s.direction == FLEXION)
		{
			cd_s.direction = EXTENSION;
			cd_s.cd_status = CD_STATUS_EXTENSION;
		}
		else if (wu_s.direction == EXTENSION)
		{
			cd_s.direction = FLEXION;
			cd_s.cd_status = CD_STATUS_FLEXION;
		}
		// Modify cool down parameters and start cool down
	}
	else if (sys.mode_prev == STATUS_COOL_DOWN)
	{
		// stop for a while and jog to origin point
		sys.mode_prev = STATUS_CANCEL_ACTION;
		sys.cancel_action_stop_time = cur_time;
		j_s.speed_level = cd_p.speed_level;
		reset_cool_down_status();
	}
	else if (sys.mode_prev == STATUS_ACTIVE_TRAINING)
	{
		j_s.speed_level = tr_p.speed_level;
		reset_training_status();
		sys.mode_prev = STATUS_CANCEL_ACTION;
		sys.cancel_action_stop_time = cur_time;
	}
	else if (sys.mode_prev == STATUS_ASSESSMENT)
	{
		j_s.speed_level = as_p.speed_level;
		reset_assessment_status();
		sys.mode_prev = STATUS_CANCEL_ACTION;
		sys.cancel_action_stop_time = cur_time;
	}
	else if (sys.mode_prev == STATUS_CANCEL_ACTION)
	{
		if (sys.cancel_action_cool_down_flag == TRUE)
		{
			if (cur_time - sys.cancel_action_stop_time >= CANCEL_ACTION_HOLD_TIME)
			{
				// stop motor
				sys.cancel_action_stop_time = 0;
				sys.mode = STATUS_COOL_DOWN;
				// exit
			}
		}
		else if (sys.cancel_action_cool_down_flag == FALSE)
		{
			if (sys.cancel_action_stop_time == 0)
			{
				if (j_s.direction == FLEXION)
				{
					if (ctr.pos_present + STOP_MARGIN_ANGLE >= j_s.target_angle)
					{
						// stop motor : set motor velocity to 0
						sys.mode = STATUS_IDLE;
						reset_jog_status();
					}
					else
					{
						; // motor is still running
					}
				}
				else if (j_s.direction == EXTENSION)
				{
					if (ctr.pos_present - STOP_MARGIN_ANGLE <= j_s.target_angle)			//[Yi-Yoo$20251015]_1 : struct name mismatch - ctr_s -> ctr 20251020
					{
						// stop motor : set motor velocity to 0
						sys.mode = STATUS_IDLE;
						reset_jog_status();
					}
					else
					{
						; // motor is still running
					}
				}
			}
			else
			{
				if (cur_time - sys.cancel_action_stop_time >= CANCEL_ACTION_HOLD_TIME)
				{
					sys.cancel_action_stop_time = 0;
					if (ctr.pos_present < ctr.rom_center)
					{
						j_s.direction = FLEXION;
					}
					else if (ctr.pos_present > ctr.rom_center)
					{
						j_s.direction = EXTENSION;
					}
					j_s.target_angle = ctr.rom_center;
					compute_jog_status();

					// set motor velocity: j_s.speed * j_s.direction

				}
			}
		}
	}
	else {
		sys.mode = sys.mode_prev;
	}
}

// Comfort zone function
void reduce_rom(void)
{
	if((sys.mode == STATUS_PASSIVE_TRAINING) || (sys.mode == STATUS_ACTIVE_TRAINING) || (sys.mode == STATUS_RESISTIVE_TRAINING))
	{
		if(tr_p.comfort_zone_enable == TRUE)
		{
			float new_val = 0.0f;
			if(tr_s.direction == FLEXION)
			{
				new_val = tr_p.rom_flexion + COMFORT_ZONE_ANGLE_STEP;
				if(new_val >= tr_p.rom_extension)
				{
					tr_p.rom_flexion = tr_p.rom_extension; // need to debate
				}
				else
				{
					tr_p.rom_flexion = new_val;
				}
			}
			else if(tr_s.direction == EXTENSION)
			{
				new_val = tr_p.rom_extension - COMFORT_ZONE_ANGLE_STEP;
				if(new_val <= tr_p.rom_flexion)
				{
					tr_p.rom_extension = tr_p.rom_flexion;
				}
				else
				{
					tr_p.rom_extension = new_val;
				}
			}
		}
	}
	else if (sys.mode == STATUS_WARM_UP)
	{
		if(wu_p.comfort_zone_enable == TRUE)				//[Yi-Yoo$20251015]_1 : typo 20251020
		{
			float new_val = 0.0f;
			if(wu_s.direction == FLEXION)
			{
				new_val = wu_p.rom_flexion + COMFORT_ZONE_ANGLE_STEP;
				if(new_val >= wu_p.rom_extension)
				{
					wu_p.rom_flexion = wu_p.rom_extension; // need to debate
				}
				else
				{
					wu_p.rom_flexion = new_val;
				}
			}
			else if(wu_s.direction == EXTENSION)
			{
				new_val = wu_p.rom_extension - COMFORT_ZONE_ANGLE_STEP;
				if(new_val <= wu_p.rom_flexion)
				{
					wu_p.rom_extension = wu_p.rom_flexion;
				}
				else
				{
					tr_p.rom_extension = new_val;
				}
			}
		}
	}
	else if (sys.mode == STATUS_COOL_DOWN)
	{
		if(cd_p.comfort_zone_enable == TRUE)
		{
			float new_val = 0.0f;
			if(cd_s.direction == FLEXION)
			{
				new_val = cd_p.rom_flexion + COMFORT_ZONE_ANGLE_STEP;
				if(new_val >= cd_p.rom_extension)
				{
					cd_p.rom_flexion = cd_p.rom_extension; // need to debate
				}
				else
				{
					cd_p.rom_flexion = new_val;
				}
			}
			else if(cd_s.direction == EXTENSION)
			{
				new_val = cd_p.rom_extension - COMFORT_ZONE_ANGLE_STEP;
				if(new_val <= cd_p.rom_flexion)
				{
					cd_p.rom_extension = cd_p.rom_flexion;
				}
				else
				{
					cd_p.rom_extension = new_val;
				}
			}
		}
	}
}

void compute_training_status(void)
{

}

void compute_warm_up_status(void)
{

}

void compute_cool_down_status(void)
{

}

void compute_assessment_status(void)
{

}

void compute_jog_status(void)
{

}

void state_machine(void)
{
	// read position data
	// read current data -> detect spasm
	// send system status message every 100 ms (10Hz) on main loop

	switch(sys.mode)
	{
	case STATUS_POWER_OFF:
		control_power_off();
	case STATUS_INITIALIZATION:
		if(sys.mode_prev == STATUS_POWER_OFF)
		{
			control_power_on();
		}
		else
		{
			control_initialization();
		}
	case STATUS_IDLE:
		control_idle();
	case STATUS_EMERGENCY_STOP:
		control_emergency_stop();		//[Yi-Yoo$20251015]_1 : function name matched 20251020
	case STATUS_SYSTEM_ERROR:
		control_system_error();
	case STATUS_WARM_UP:
		control_warm_up();
	case STATUS_COOL_DOWN:
		control_cool_down();
	case STATUS_PASSIVE_TRAINING:
		control_passive_training();
	case STATUS_ACTIVE_TRAINING:
		control_active_training();
	case STATUS_ASSESSMENT:
		control_assessment();
	case STATUS_CANCEL_ACTION:
		control_cancel_action();
	}
}
