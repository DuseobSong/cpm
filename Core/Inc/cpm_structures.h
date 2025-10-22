/*
 * cpm_structures.h
 *
 *  Created on: Sep 21, 2025
 *      Author: duseo
 */

#ifndef INC_CPM_STRUCTURES_H_
#define INC_CPM_STRUCTURES_H_

#include "stdio.h"
#include "stdint.h"
#include "math.h"
#include "cpm_parameters.h"

typedef struct {
	uint8_t id;
	uint8_t baudrate;
	uint8_t status_return_level;
	uint8_t operating_mode;
	int16_t current_limit;
	int32_t acceleration_limit;
	int32_t velocity_limit;
	int32_t upper_pos_lim;
	int32_t lower_pos_lim;
	uint8_t controller_state;
	int32_t profile_acceleration;
	int32_t profile_velocity;
	uint8_t torque_enable;
	int16_t current_offset;
	int32_t velocity_offset;
	int16_t goal_current;
	int32_t goal_velocity;
	int32_t goal_position;
	int32_t present_current;
	int32_t present_velocity;
	int32_t present_position_pulse;
	int8_t inverter_temp;
	int8_t motor_temp;
	uint8_t error_code;
	uint8_t dxl_error_code;
} MotorStatus;

typedef struct {
	uint8_t rom_extension_set; // initial value
	uint8_t rom_flexion_set; // initial value
	uint8_t spasm_sensitivity; // adjustable

	uint8_t extension_resist_level; // adjustable
	uint8_t extension_assist_level; // adjustable
	uint8_t flexion_resist_level; // adjustable
	uint8_t flexion_assist_level; // adjustable
	uint8_t speed_level; // selectable
} AssessmentParameters;

typedef struct {
	uint8_t as_mode;

	uint8_t rom_extension;
	uint8_t rom_flexion;

	float spasm_th;
	float speed;

	uint8_t pause;

	uint8_t jog_enabled;
} AssessmentStatus;

typedef struct {
	float target_angle;
	float direction;
	float rom_flexion;
	float rom_extension;
	float rom_center;

	float pos_present;
	float pos_previous;
	float current_present;
	float current_previous;
	float velocity;
	float cmd_vel;

	uint8_t jog_flag;
} ControlStatus;

typedef struct {
	uint8_t mode;

	uint8_t speed_level;
	uint8_t oscilation_speed_level;
	uint8_t assist_extension_level;
	uint8_t assist_flexion_level;
	uint8_t resist_extension_level;
	uint8_t resist_flexion_level;
	uint8_t rom_flexion_set;
	uint8_t rom_extension_set;
	uint8_t spasm_sensitivity;
	uint8_t timer_min;
	uint8_t timer_sec;

	uint32_t pause_on_end_duration;

	float speed;
	float assist_extension_force;
	float assist_flexion_force;
	float resist_extension_force;
	float resist_flexion_force;
	float rom_flexion;
	float rom_extension;
	float rom_center;
	float spasm_threshold;  // kgf

	uint32_t timeout; // timeout = ((uint32_t)timer_min * 60 + (uint32_t)timer_sec) * 1000

	uint8_t pause_on_end_enable;
	uint8_t oscilation_enable;
	uint8_t comfort_zone_enable;
} TrainingParameters;

typedef struct {
	uint8_t mode;
	uint8_t tr_status;

	float target_angle;

	uint8_t pause_on_end_flag;
	uint8_t oscilation_flag;
	uint8_t pause_flag;

	uint32_t direction_change_pause_start_time;
	uint32_t pause_on_end_start_time;

	uint32_t pause_start_time;

	uint32_t training_start_time; // timestamp in tick

	uint8_t cycle_cnt;
	uint8_t oscilation_cnt;
	uint8_t oscilation_location;

	float direction;

} TrainingStatus;

typedef struct {
	uint8_t wu_status;

	float target_extension_angle;
	float target_flexion_angle;
	float direction;

//	uint32_t warm_up_pause_time;

//	uint32_t pause_on_end_start_time;
//	uint32_t pause_on_end_flag;

	uint8_t rom_extension_reached;
	uint8_t rom_flexion_reached;
	uint8_t process_end_flag;

	uint32_t direction_change_pause_start_time;

	uint8_t pause;

} WarmUpStatus;

typedef struct {
	uint8_t speed_level;
	uint8_t next_mode;

	float speed;
	float rom_flexion;
	float rom_extension;
	float rom_center;

//	uint32_t pause_on_end_duration;

//	uint8_t pause_on_end_enable;
	uint8_t comfort_zone_enable;

} WarmUpParameters;

typedef struct {
	uint8_t cd_status;

	float target_extension_angle;
	float target_flexion_angle;
	float direction;

//	uint32_t cool_down_pause_time;

//	uint32_t pause_on_end_start_time;
//	uint32_t pause_on_end_flag;

	uint8_t process_end_flag;

	uint32_t direction_change_pause_start_time;

	uint8_t pause_enabled;
	uint8_t pause;

} CoolDownStatus;

typedef struct {
	uint8_t speed_level;
	uint8_t next_mode;

	float speed;
	float rom_flexion;
	float rom_extension;
	float rom_center;

//	uint32_t pause_on_end_duration;

//	uint8_t pause_on_end_enable;
	uint8_t comfort_zone_enable;

} CoolDownParameters;

typedef struct {
	float target_angle;
	float speed;

	uint8_t speed_level;
	uint8_t direction;
} JogStatus;

typedef struct {
	uint8_t mode;
	uint8_t mode_prev;
	uint8_t motor_torque;
	uint8_t error_code;

	uint32_t position_pulse_offset;
	uint16_t current_offset;

	uint8_t initialized;

	uint8_t cancel_action_cool_down_flag;
	uint32_t cancel_action_stop_time;
	uint8_t error_cool_down_flag;
} SystemStatus;

typedef struct {
	uint16_t overload_cnt;
	uint8_t sensitivity;
	uint16_t detect_cnt;
	uint8_t detect_flag;
} SpasmStatus;

typedef struct {
	char rx_buffer[200];
	char tx_buffer[200];
	uint8_t msg_rcv_flag;
	uint8_t msg_send_req_flag;
	uint8_t error_code;
} Communication;

typedef struct {
	uint32_t mtr_pos_update_tick;
	uint32_t mtr_velocity_update_tick;
	uint32_t mtr_current_update_tick;
	uint32_t control_loop_tick;
} Timestamp;

typedef struct {
	uint8_t red;
	uint8_t blue;
	uint8_t green;
	uint8_t enable;
} LED;

typedef struct {
	uint32_t data_offset[2];
	uint32_t data_raw[2];
	float converted_data[2];
	uint8_t ready[2];
} Loadcell;

typedef struct {
	int16_t offset[4];
	volatile int16_t read_value[4];
	volatile float volt_value[4];
	uint8_t ready[4];

	float force_sum_upper_left;
	float force_sum_upper_right;
	float force_sum_lower_left;
	float force_sum_lower_right;
	float force_upper;
	float force_lower;

	uint8_t sample_cnt;

} PressureSensor;

typedef struct {
	uint8_t upper_limit;
	uint8_t lower_limit;
	uint8_t e_stop;
} Switch;

#endif /* INC_CPM_STRUCTURES_H_ */
