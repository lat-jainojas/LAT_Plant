#ifndef SRL_LOG_COMMON_H
#define SRL_LOG_COMMON_H

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <stdlib.h>

/* one serial data frame size */
#define LOG_FRAME_SIZE 200 // This is important as sent from transmitter side every cycle these many number of bytes
#define LOG_FRAME_SIZE2 166 // This is important as sent from transmitter side every cycle these many number of bytes

#define BYTES 4 // For example use 4 for float transfer and 8 for double data type transfer
#define BYTES2 4 // For example use 4 for float transfer and 8 for double data type transfer


#define MAX_BUFF   32000000 // 20 MB ie   number_of_vars(=25) * sizeof(double) * cycles_per_sec(=1000) * no_of_secs(=100)                                     // 110 * 100 * 40
#define MAX_BUFF2  32000000 // 20 MB ie   number_of_vars(=25) * sizeof(double) * cycles_per_sec(=1000) * no_of_secs(=100) 

#pragma pack(1)

typedef struct {
	// INS variables to be logged
	uint32_t t_gps;
	float pos_sensed[3];
	float vel_sensed[3];
	float acc_sensed[3];
	float euler_angles_sensed[3];
	float bdrate_sensed[3];
	//int count_ins1;
	//int count_ins2;
} ins_log_structure;

typedef struct {
	// Autopilot variables to be logged
	float pos_dem[3]; // x_dem,y_dem,z_dem
	float vel_dem[3]; // u_dem,v_dem,w_dem
	float acc_dem[3]; // accx_dem,accy_dem,accz_dem
	float euler_angles_dem[3]; // phi_dem,theta_dem,psi_dem
	float bdrate_dem[3]; // p_dem(roll_dem), q_dem(pitch_dem), r_dem(yaw_dem)
	float bdrate_dot_dem[3]; // p_dot_dem, q_dot_dem,r_dot_dem
	float thrust[4];	// tf1,tf2, tb1,tb2 (or) tzf2,tzf3,tzf6,tzf7
	float thrust_gen[4];
} autopilot_log_structure;

typedef struct {
	uint8_t flg_intgr;
	uint8_t flg_drvt;
	uint8_t flg_sqrt1;
	uint8_t flg_sqrt2;
	uint8_t flg_sqrt3;
	uint8_t flg_sol_lim;
	uint8_t flg_intwindup;
}flg_strct;

typedef struct {
	int pwm1;
	int pwm2;
	int pwm3;
	int pwm4;
} motor_log_structure;

typedef struct
{
	uint8_t hdr[2];
	uint8_t health;
	uint8_t status;
	uint64_t t_rtc;
	ins_log_structure ins_log;
	autopilot_log_structure ap_log;
	flg_strct flg_phi;
	flg_strct flg_theta;
	flg_strct flg_psi;
	flg_strct flg_p;
	flg_strct flg_q;
	flg_strct flg_r;
	flg_strct flg_u;
	flg_strct flg_v;
	flg_strct flg_w;
	flg_strct flg_x;
	flg_strct flg_y;
	flg_strct flg_z;
	uint16_t checksum;
}log_struct;

#pragma pack(1)
typedef struct
{
	float time;
	float t;
	uint32_t ins_arrival_time;
	float plant_exec_time;
	uint32_t ins_data_miss;

	float ideal_plant_state[12];
	float gnc_state_dem[12];

	uint16_t pwm_out[12];
	float actr_out[12];
	uint16_t rpm_out[4];
}oil_log_sturct;
#endif // SRL_LOG_COMMON_H
