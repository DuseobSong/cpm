/*
 * cpm_parameters.h
 *
 *  Created on: Sep 23, 2025
 *      Author: duseo
 */

#ifndef INC_CPM_PARAMETERS_H_
#define INC_CPM_PARAMETERS_H_

#include "stdio.h"

#ifndef ENABLE
#define ENABLE 1
#endif

#ifndef DISABLE
#define DISABLE 0
#endif

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

// System status
#define STATUS_POWER_OFF 			0x00
#define STATUS_INITIALIZATION 		0x01
#define STATUS_IDLE 				0x02
#define STATUS_EMERGENCY_STOP 		0x03
#define STATUS_SYSTEM_ERROR 		0x04
#define STATUS_WARM_UP 				0x05
#define STATUS_COOL_DOWN 			0x06
#define STATUS_PASSIVE_TRAINING 	0x14
#define STATUS_ACTIVE_TRAINING 		0x1E
#define STATUS_RESISTIVE_TRAINING 	0x28
#define STATUS_ASSESSMENT 			0x32
#define STATUS_CANCEL_ACTION		0x44

// Instruction code
#define INST_REQUEST_SYSTEM_STATUS 		0x01
#define INST_SYSTEM_INITIALIZE 			0x02
#define INST_EMERGENCY_STOP 			0x03
#define INST_SYSTEM_POWER_OFF 			0x04
#define INST_MOVE 						0x05
#define INST_SET_LED_COLOR 				0x06
#define INST_PASSIVE_TRAINING 			0x14
#define INST_ACTIVE_TRAINING 			0x1E
#define INST_ASSESSMENT 				0x32
#define INST_QUIT_ACTION 				0x64
#define INST_PAUSE_ACTION 				0x65
#define INST_RESUME_ACTION 				0x66
#define INST_REDUCE_ROM 				0x69
#define INST_REQUEST_TRAINING_STATUS 	0xC9
#define INST_REQUEST_DEBUGGING_STATUS 	0xFD

// Spasm sensitivity
#define SPASM_SENS_2KGF 		0x01
#define SPASM_SENS_3KGF 		0x02
#define SPASM_SENS_4KGF 		0x03
#define SPASM_SENS_5KGF 		0x04
#define SPASM_SENS_6_5KGF 		0x05
#define SPASM_SENS_8KGF 		0x06
#define SPASM_SENS_10KGF 		0x07
#define SPASM_SENS_12KGF 		0x08

// Speed
#define SPEED_STOP				0x00 // 0.00 RPM
#define SPEED_35DEG_MIN 		0x01 // 0.10 RPM
#define SPEED_80DEG_MIN 		0x02 // 0.22 RPM
#define SPEED_125DEG_MIN 		0x03 // 0.35 RPM
#define SPEED_150DEG_MIN 		0x04 // 0.42 RPM
#define SPEED_175DEG_MIN 		0x05 // 0.49 RPM
#define SPEED_220DEG_MIN 		0x06 // 0.61 RPM
#define SPEED_265DEG_MIN 		0x07 // 0.74 RPM
#define SPEED_310DEG_MIN 		0x08 // 0.86 RPM
#define SPEED_355DEG_MIN 		0x09 // 0.98 RPM
#define SPEED_400DEG_MIN 		0x0A // 1.11 RPM

#define SPEED_35DPM_TO_RPM		10 // * 0.01 RPM
#define SPEED_80DPM_TO_RPM		22 // * 0.01 RPM
#define SPEED_125DPM_TO_RPM		35 // * 0.01 RPM
#define SPEED_150DPM_TO_RPM		42 // * 0.01 RPM
#define SPEED_175DPM_TO_RPM		49 // * 0.01 RPM
#define SPEED_220DPM_TO_RPM		61 // * 0.01 RPM
#define SPEED_265DPM_TO_RPM		74 // * 0.01 RPM
#define SPEED_310DPM_TO_RPM		86 // * 0.01 RPM
#define SPEED_355DPM_TO_RPM		98 // * 0.01 RPM
#define SPEED_400DPM_TO_RPM		111 // * 0.01 RPM

//Warm-up speed
#define WARM_UP_SPEED_35DEG_MIN 	0x01	// 0.10 RPM
#define WARM_UP_SPEED_80DEG_MIN 	0x02 	// 0.22 RPM
#define WARM_UP_SPEED_125DEG_MIN 	0x03	// 0.35 RPM
#define WARM_UP_SPEED_150DEG_MIN 	0x04 	// 0.42 RPM

// Assist level
#define ASSIST_NO_ASSIST 		0x00
#define ASSIST_LEVEL_1 			0x01
#define ASSIST_LEVEL_2 			0x02
#define ASSIST_LEVEL_3 			0x03
#define ASSIST_LEVEL_4 			0x04
#define ASSIST_LEVEL_5 			0x05
#define ASSIST_LEVEL_6 			0x06
#define ASSIST_LEVEL_7 			0x07
#define ASSIST_LEVEL_8 			0x08
#define ASSIST_LEVEL_9 			0x09
#define ASSIST_LEVEL_10 		0x0A

// Resist level
#define RESIST_NO_RESIST 		0x00
#define RESIST_LEVEL_1 			0x11
#define RESIST_LEVEL_2 			0x12
#define RESIST_LEVEL_3 			0x13
#define RESIST_LEVEL_4 			0x14
#define RESIST_LEVEL_5 			0x15
#define RESIST_LEVEL_6 			0x16
#define RESIST_LEVEL_7 			0x17
#define RESIST_LEVEL_8 			0x18
#define RESIST_LEVEL_9 			0x19
#define RESIST_LEVEL_10			0x1A

// Active training
#define EXTENSION_FORCE_DETECTION_THRESH 1.0f
#define FLEXION_FORCE_DETECTION_THRESH 1.0f

// Assessment mode
#define ASSESS_RANGE 			0x01
#define ASSESS_TORQUR 			0x02
#define ASSESS_ACTIVE_RANGE 	0x03

// Comfort zone
#define COMFORT_ZONE_ANGLE_STEP 5.0f // deg

// Warm-up / Cool-down
#define WARM_UP_STEP_ANGLE 		5.0f // deg

// Oscilation
#define OSCILATION_RANGE 		10.0f // DEG
#define OSCILATION_CNT 			3

// Motor direction
#define EXTENSION 				1
#define FLEXION 				2

// Default values
#define DEFAULT_ROM_MIN					0.0f // DEG
#define DEFAULT_ROM_MAX					130.0f // DEG
#define DEFAULT_OMEGA 					0x04 // 150 deg/min
#define DEFAULT_FLEXION_ASSIST_LEVEL 	0x00 // no assist
#define DEFAULT_EXTENSION_ASSIST_LEVEL 	0x00 // no assist
#define DEFAULT_FLEXION_RESIST_LEVEL 	0x00 // no resist
#define DEFAULT_EXTENSION_RESIST_LEVEL 	0x00 // no resist
#define DEFAULT_SPASM_SENSIVITY 		0x04 // 5kgf

// Constants
#define C_PRESSURE_V_TO_KGF				0.123f // TBD
#define C_LOADCELL_V_TO_KGF				0.123f // TBD
#define C_FORCE_TO_CURRENT_DELTA		0.123f // TBD

// Training status
#define TR_STATUS_FLEXION 				0x01
#define TR_STATUS_EXTENSION 			0x02
#define TR_STATUS_OSCILATION 			0x03
#define TR_STATUS_PAUSE_ON_END 			0x04
#define TR_STATUS_PAUSE 				0x05
#define TR_STATUS_DIRECTION_CHANGE_PAUSE 0x06

// Warm up / cool down status
#define WU_STATUS_FLEXION 				0x01
#define WU_STATUS_EXTENSION 			0x02
#define WU_STATUS_DIRECTION_CHANGE_PAUSE 0x03

#define CD_STATUS_FLEXION				0x04
#define CD_STATUS_EXTENSION				0x05
#define CD_STATUS_DIRECTION_CHANGE_PAUSE 0x06

// Direction change
#define DIRECTION_CHANGE_PAUSE_TIME 	200 // [ms]

// Quit action
#define CANCEL_ACTION_HOLD_TIME			500 // [ms]
#define CANCEL_ACTION_DELAY_ANGLE		2 // deg

// Stop margin
#define STOP_MARGIN_ANGLE				0.5f

// Initialization
#define INIT_ANGLE 						10.0f

// Limit
#define LIM_CURRENT 					2000 	// [A]     * 0.01 = 20 A
#define LIM_ACCELERATION				10 		// [rev/min^2] * 10 = 100 rev/min^2
#define LIM_VELOCITY					111		// [RPM]   * 0.01 = 400 deg/min
#define LIM_ROM_EXTENSION				0 		// 0 DEG
#define LIM_ROM_FLEXION					130 	// 130 DEG
#define LIM_ROM_EXTENSION_PULSE			0 		// [pulse] * 0.006866 = 0.0 DEG
#define LIM_ROM_FLEXION_PULSE			18950	// [pulse] * 0.006866 = 130 DEG

#define PRESSURE_SENSOR_SAMPLE_TH		5

// Load cell
#define LC_V_TO_KGF						1.0f

// Error codes
typedef enum {
	ERR_PRESSURE_SENSOR_RESET_FAILED = 1,
	ERR_LOADCELL_RESET_FAILED,
	ERR_E_STOP,
	ERR_SPASM
} ErrorCode;


#endif /* INC_CPM_PARAMETERS_H_ */
