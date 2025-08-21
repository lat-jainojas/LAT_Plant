
#include "Task_Scheduler.h"
 S_TASK_SCHEDULER s_task_scheduler;



void init_task_scheduler()
{    
    s_task_scheduler.main_loop_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.fdm_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.telemetry_receive_refresh_rate = 500; // 100 hz
    s_task_scheduler.telemetry_send_refresh_rate = 100; // 1000 hz
    s_task_scheduler.ground_model_refresh_rate = 1000; // 1000
    s_task_scheduler.data_logging_rate = 100; // 100 hz
    s_task_scheduler.xplane_sil_refresh_rate = 1000; // 50 hz
    s_task_scheduler.actuator_dynamics_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.rotor_dynamics_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.pseudo_ins_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.wind_model_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.battery_dynamics_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.esc_dynamics_refresh_rate = 1000; // 1000 hz
    s_task_scheduler.motor_in_loop_refresh_rate = 100; // 100 hz
    s_task_scheduler.data_out_socket_refresh_rate = 20; // 20 hz
    s_task_scheduler.log_to_shared_memory_rate = 1000; // 1000 hz
}
