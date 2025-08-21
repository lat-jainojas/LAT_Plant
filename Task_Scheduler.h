#include <stdint.h>
#include <stdio.h>
extern void init_task_scheduler();

#pragma once
typedef struct 
{
    uint16_t main_loop_refresh_rate; // Rate at which the main loop is refreshed
    uint16_t fdm_refresh_rate; // Rate at which the FDM is refreshed
    uint16_t telemetry_receive_refresh_rate; // Rate at which telemetry data is sent
    uint16_t telemetry_send_refresh_rate; // Rate at which telemetry data is sent
    uint16_t ground_model_refresh_rate; // Rate at which the ground model is updated
    uint16_t data_logging_rate; // Rate at which data is logged
    uint16_t xplane_sil_refresh_rate; // Rate at which X-Plane SIL is refreshed
    uint16_t actuator_dynamics_refresh_rate; // Rate at which actuator dynamics are refreshed
    uint16_t rotor_dynamics_refresh_rate; // Rate at which rotor dynamics are refreshed
    uint16_t pseudo_ins_refresh_rate; // Rate at which pseudo INS is refreshed
    uint16_t wind_model_refresh_rate; // Rate at which the wind model is updated
    uint16_t battery_dynamics_refresh_rate; // Rate at which battery dynamics are refreshed
    uint16_t esc_dynamics_refresh_rate; // Rate at which ESC dynamics are refreshed
    uint16_t motor_in_loop_refresh_rate; // Rate at which motor in loop dynamics are refreshed
    uint16_t data_out_socket_refresh_rate; // Rate at which data is sent out
    uint16_t log_to_shared_memory_rate; // Rate at which data is logged to shared
    /* data */
}S_TASK_SCHEDULER;

extern S_TASK_SCHEDULER s_task_scheduler;

