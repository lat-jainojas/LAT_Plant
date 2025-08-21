#include "stdio.h"
#include "stdint.h"
#include "plant.h"

#pragma __attribute__ ((pack(1))
struct ins_data{
        float latitude ;
        float longitude;
        float Alt;
        float V_bd_ins[3];
        float V_ned_ins[3];
        float ax_bd_ins[3];
        float Body_rate_bf_ins[3];
        float attitude[3];
};

#pragma pack(1)
struct struct_plant_dat
{
	uint8_t tx_hdr[2];

    float latitude ;
    float longitude;
    float Alt;
    float V_bd_ins[3];
    float V_ned_ins[3];
    float ax_bd_ins[3];
    float Body_rate_bf_ins[3];
    float attitude[3];

    uint8_t tx_gps_fix;
    uint8_t data_valid;

    uint32_t time;
    uint16_t checksum;
};

struct param_send_1000Hz
{
	uint8_t header[2];

	uint8_t msg_length;
	uint8_t msg_ID;

	uint32_t time;
	float accel_bd_ins[3];
	float body_rate_bf_ins[3];

    uint8_t tx_gps_fix;
    uint8_t data_valid;
	uint16_t checksum;
};

struct param_send_200Hz
{
	uint8_t header[2];

	uint8_t msg_length;
	uint8_t msg_ID;

	uint32_t time;
	float vel_bd_ins[3];
	float attitude[3];
    uint8_t tx_gps_fix;
    uint8_t data_valid;
	uint16_t checksum;
};

#pragma pack(push, 1)
struct param_send_100Hz
{
	uint8_t header[2];

	uint8_t msg_length;
	uint8_t msg_ID;

	uint32_t time;
    float latitude ;
    float longitude;
    float Alt;
    float V_ned_ins[3];
    float speed_tas;
    float speed_gs;
    uint8_t tx_gps_fix;
    uint8_t data_valid;
	uint16_t checksum;
};
#pragma pack(pop)


#pragma pack(push, 1)
struct param_send_100Hz_LAT
{
    uint8_t header[2];
    uint16_t msg_length;
	uint8_t msg_ID;
    uint8_t set_home;
    uint32_t plant_cycles;
    double time;
    double position[3];
    float velocity_ef[3];
    float accel_body[3];
    float gyro[3];
    float wind_ef[3];
    float airspeed;
    float airspeed_pitot;
    float battery_voltage;
    float battery_current;
    uint32_t motor_mask;
    float accel_earth[3];
    int32_t home[3];
    uint16_t checksum;
};
#pragma pack(pop)

struct Struct_Gnc_Out
{
	uint8_t gnc_hdr[2];
	uint32_t time;
	uint32_t tick_ins_arrival;
	uint32_t ins_data_miss;

	float frame_b_vel_dem[3];
	float bdrate_dem[3];
	float euler_angles_dem[3];
	float bdrate_dot_dem[3];
	uint16_t gnc_pwm_out[quad_num_motors + fwv_motors + num_actuator];

#ifdef MOTOR_IN_LOOP
	uint16_t gnc_rpm_out[quad_num_motors + fwv_motors ];
#endif

	uint16_t gnc_out_Checksum;
};
