/*
 * pcm.h
 *
 *  Created on: Sep 21, 2025
 *      Author: duseo
 */

#ifndef INC_CPM_H_
#define INC_CPM_H_

#include "main.h"
#include "cpm_structures.h"
#include "cpm_parameters.h"


TrainingParameters tr_p;
AssessmentParameters as_p;
WarmUpParameters wu_p;
CoolDownParameters cd_p;

TrainingStatus tr_s;
AssessmentStatus as_s;
WarmUpStatus wu_s;
CoolDownStatus cd_s;
JogStatus j_s;
LED led_s;

MotorStatus mtr;
SystemStatus sys;
ControlStatus ctr;

SpasmStatus spasm;
PressureSensor prs;
Switch sw;
Communication comm;

void initialize_system(void);

void reset_motor_status(void);
void reset_system_status(void);
void reset_control_status(void);
void reset_training_status(void);
void reset_warm_up_status(void);
void reset_coold_down_status(void);
void reset_spasm_status(void);
void reset_communication_status(void);
void reset_timestamp(void);
void reset_led_status(void);
void reset_loadcell_status(void);
void reset_pressure_sensor_status(void);
void reset_switch_status(void);

void compute_training_status(void);
void compute_warm_up_status(void);
void compute_cool_down_status(void);
void compute_assessment_status(void);
void compute_jog_status(void);

void reset_training_parameters(void);
void update_loadcell_data(void);
void update_pressure_status(void);

void control_power_off(void);
void control_power_on(void);
void control_initialization(void);
void control_system_error(void);
void control_e_stop(void);
void control_idle(void);

void set_warm_up_parameters(void);
void set_cool_down_parameters(void);

void control_warm_up(void);
void control_cool_down(void);
void control_passive_training(void);
void control_active_training(void);
void control_assessment(void);

void reduce_rom(void);
void jog(void);

void detect_spasm(void);


#endif /* INC_CPM_H_ */

