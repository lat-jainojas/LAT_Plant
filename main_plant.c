//#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/mman.h>
#include <sys/shm.h>
#include <sys/ipc.h>
#include <netinet/in.h>
#include <linux/types.h>
#include <math.h>
#ifdef DEBUG
#include <fenv.h>
#endif
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdbool.h>
#include "plant.h"
#include "aero.h"
#include "common_variable.h"
#include "math_util.h"
#include "Forces_and_moments_rotors.h"
#include "pseudo_ins.h"
#include "rt.h"
#include "log/srl_log_common.h"
#include "measure.h"
#include "srl_io.h"
#include "iface_plant.h"
#include "xplane_sil.h"
#include "Ground_model.h"
#include "rotor_dynamics.h"
#include "Actuator_dynamics.h"
#include "data_out_socket.h"
#include "Task_Scheduler.h"
#include "serial_io.h"
#include "aero_knn.h"

#include <stdint.h>
#include <string.h>
#include <stddef.h>
#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  /* Link with ws2_32.lib */
#else
  #include <arpa/inet.h>
  #include <netinet/in.h>
  #include <sys/socket.h>
  #include <unistd.h>
#endif


struct sched_attr attr;

#define LOG_BYTES sizeof(log_struct)

#define SIZE_CRC 2
#define SIZE_HDR 2

#pragma pack(1)

static int sched_setattr(pid_t pid,const struct sched_attr *attr,unsigned int flags)
{
	return syscall(__NR_sched_setattr, pid, attr, flags);
}

static int sched_getattr (pid_t pid, struct sched_attr *attr,unsigned int size, unsigned int flags)
{
	return syscall (__NR_sched_getattr, pid, attr, size, flags);
}



int key , shm_id;
VEHICLE_STATES vehicle;



char string_1[] = "XPLANE_MODEL_RUNNING";
char string_2[] = "XPLANE_VISUALISATION(RK4)";
char string_3[] = "RK4_ONLY";

volatile float t_debug1 = 0, t_debug2 = 0;
volatile unsigned int g_ui_dbg_var_1 = 0, g_ui_dbg_var_2 = 0;
float time_gnc = 0.0f;

int rx_bytes_p0 = 0, rx_bytes_temp_p0 = 0,tx_bytes = 0, tx_bytes_temp = 0, rx_loops_done_p0 = 0;
int rx_bytes_p1 = 0, rx_bytes_temp_p1 = 0,rx_loops_done_p1 = 0;
int ptr = 0;

struct Struct_Gnc_Out s_gnc_out;

struct param_send_1000Hz s_send_param_1000hz;
struct param_send_200Hz s_send_param_200hz;
struct param_send_100Hz s_send_param_100hz;
struct param_send_100Hz_LAT s_send_param_100hz_lat;
S_DATA_LAT_IN s_gnc_parsed_data;

int rx_bytes_count_temp = 0 ,rx_bytes_count = 0, receiving_loop_done = 0;
volatile unsigned char rx_data_temp_buffer[sizeof(s_gnc_out)], rx_data_buffer[sizeof(s_gnc_out)] , rx_data_final_buffer[sizeof(s_gnc_out)];
_Bool rx_data_incomplete = 0;



volatile unsigned char rx_data_p0[sizeof(s_gnc_out)], rx_data_p0_buf[sizeof(s_gnc_out)], rx_data_p0_prev[sizeof(s_gnc_out)], rx_data_p0_buf_temp[sizeof(s_gnc_out)];
volatile unsigned char rx_data_p1[200], rx_data_p1_buf[200], rx_data_p1_prev[200], rx_data_p1_buf_temp[280];
unsigned char incomplete_p0 = 0;

struct struct_plant_dat s_plant_tx_data;
unsigned char tx_data_buf[sizeof(s_plant_tx_data)-2], tx_data_init[sizeof(s_plant_tx_data)-2];

unsigned char framesync = 0;
int ctr_obc_data_none = 0, ctr_obc_data_hdr_correct = 0;
unsigned char *plant_log_addr, *plant_log_addr2;
unsigned char *shm_current_addr, *shm_current_addr2;
unsigned char tx_crc[SIZE_CRC], rx_crc[SIZE_CRC];
unsigned char tx_hdr[SIZE_HDR] = {0x70,0x52}, rx_hdr[SIZE_HDR];

struct ins_data ins_state_plant_out;
strct_home_states s_home_state;

unsigned int ins_data_miss = 0;


int flg_sitl_mode;

int received_gnc_count = 0 ;

float t_step_plant = 0.0f;

int N = 1;
float t_step_act = 0.0f;
float t_step_rot = 0.0f;
float t_step_ins = 0.0f;
FILE *fp_plant   = NULL;
struct shm_plant  *plant_plot_logptr = NULL;

uint16_t pwm_in[quad_num_motors + fwv_motors] = {0};
uint16_t pwm_old[quad_num_motors + fwv_motors] = {0};
uint16_t mil_rpm[quad_num_motors + fwv_motors] = {0};
uint16_t gnc_rpm_in[quad_num_motors + fwv_motors] = {0};
uint16_t pwm_out_esc[quad_num_motors + fwv_motors] = {0};
extern float rotor_force_out[quad_num_motors + fwv_motors] = {0.0f};
float rotor_speed[quad_num_motors + fwv_motors] = {0.0f};

uint16_t pwm_in_servo[num_actuator]={0},pwm_out_servo[num_actuator]={0};


float delay_array_T[2000] = {0.0f};
float delay_array_T1[2000] = {0.0f};
int delay_array_length    = 1;
int delayed_ins_use  = 0;

int delay_array_length_pwm = (int)(1000.0 * 0.06f) ;  // delay_array_length =  (int)(Plant_freq*delay_in_seconds);
uint16_t bufferarray_pwm[2000][quad_num_motors + fwv_motors] = {0};
int delay_array_length_pwm_servo = (int)(1000.0 * 0.06f) ;  // delay_array_length =  (int)(Plant_freq*delay_in_seconds);
uint16_t bufferarray_pwm_servo[2000][num_actuator] = {0};

float Plane_state[NUM_STATEVARS];
float ideal_plane_state[NUM_STATEVARS];
float Ins_states[9];


int main()
{
	// data_out_socket_tcp_ip();
	// v_data_out_socket_udp; // uncomment if you want to send data out of plant via udp for plotting purpose

	// Lock all memory to avoid page faults
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        perror("mlockall failed");
        return 1;
    }

	pthread_t thread[100]; /* U can create multiple threads in the future, right now we are using only one thread */
	int thread_return = 0;
	int * thread_status = 0;
	int thread_call_num = 0;
	pthread_attr_t attr;
    struct sched_param param;


	// Initialize thread attributes
      pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    //pthread_attr_setschedpolicy(&attr, SCHED_FIFO);  // Real-time policy

     //Set real-time priority (1–99). Higher = more priority.
    param.sched_priority = 80;
   pthread_attr_setschedparam(&attr, &param);

	// commenting for now as it is not recognising CPU_ZERO, TODO: rajat: 19 July 2025, check if this is needed
    // Optionally set CPU affinity to core 0
    // cpu_set_t cpuset;
    // CPU_ZERO(&cpuset);
    // CPU_SET(0, &cpuset);  // Pin to CPU 0
    // pthread_attr_setaffinity_np(&attr, sizeof(cpu_set_t), &cpuset);

	// making stack deterministic
	//stack_prefault(); 
	
    // Create thread
    if (pthread_create(&thread[thread_call_num], &attr, main_rt, NULL) != 0) {
        perror("pthread_create failed");
        return 1;
    }

	thread_return = pthread_join(thread[thread_call_num], &thread_status);

	return 0;
}


void* main_rt()
{
	_Bool ARMED  = 0;
	int loop = 0;
	int port_check;

	float pos[3] = {0.0f};
	float latitude_point = 0.0f, longitude_point = 0.0f, Alt = 0.0f;
	float V_bd_ins[3] = {0.0f}, V_ned_ins[3] = {0.0f}, ax_bd_ins[3] = {0.0f}, Body_rate_bf_ins[3] = {0.0f}, attitude[3] = {0.0f};

	float acc_real_plant[3] = {0.0f};

   	struct timespec next;
	struct timespec now;

	next.tv_nsec =0, next.tv_sec = 0;
	now.tv_nsec =0, now.tv_sec = 0;
	int64_t loop_time_dt=0;
	uint8_t fd_serial_gnc = 0;

	//Array initialization
	array_initd(ideal_plane_state,15);
	array_initd(Ins_states,9);
	array_initd(rx_data_final_buffer,8);

	// initialises the rate at which different modules are called 
	init_task_scheduler();

	init_common_variable();

	init_plant();

	// init serial port for GNC
    fd_serial_gnc = serial_open("/dev/ttyUSB1", 115200);
	if (fd_serial_gnc < 0) {
		fprintf(stderr, "Failed to open serial port for GNC\n");
		return NULL;
	}

	// UAV states initialiser based on SITL or XPLane_SITL
#ifndef XPLANE_IN_LOOP
	fn_uav_states_init(flg_sitl_mode,&latitude_point,&longitude_point,&Alt,&V_bd_ins ,&V_ned_ins,&ax_bd_ins,&Body_rate_bf_ins,&attitude);//OBC IN LOOP AKA SITL
	lat_long_to_xy( latitude_point, longitude_point, Alt,ideal_plane_state + 9);
#endif


#ifdef XPLANE_IN_LOOP
	fn_uav_states_init(flg_sitl_mode,&latitude_point,&longitude_point,&Alt,&V_bd_ins ,&V_ned_ins,&ax_bd_ins,&Body_rate_bf_ins,&attitude);//XPLANE SITL
#endif

	v_Ins_State_Plant_Out_Fill(latitude_point,longitude_point,Alt,V_bd_ins ,V_ned_ins,ax_bd_ins,Body_rate_bf_ins,attitude);

	v_Ideal_Plane_State_Fill(V_bd_ins,Body_rate_bf_ins,pos);

	v_INS_States_Fill(V_ned_ins,attitude);

	Fill_Plant_Data_for_Transmition();

	// Initialize the task scheduler
	clock_gettime(CLOCK_MONOTONIC, &next);
	int64_t delay_ns = 0;

	s_send_param_100hz_lat.set_home =0;
	vehicle.use_direct_aero_model =1; // 0 for old linear model 1 for knn model 


	while (1)  
	{
		s_gnc_parsed_data.ardu_home_set_done  =1;
		// first iteration loop will be 0, also t=0 will run
		// handles real time scheduling at s_task_scheduler.fdm_refresh_rate frequency
		// manages overruns

		//sudo apt install linux-lowlatency-hwe-22.04
		// here 22.04 is linux version, ensure that you have this installed in linux machine you are using
		rt_scheduler_tick(&next,  s_task_scheduler.main_loop_refresh_rate, &delay_ns, &loop_time_dt); 
		t = t + ((double_t)(loop_time_dt))/1000000000LL; // important to keep it here, as loop_time_dt is updated in rt_scheduler_tick, first time it will be 0, to keep t=0 first iteration
		t_step_plant = ((float)(loop_time_dt))/1000000000LL;
		t_step_rot   = t_step_plant;
		t_step_act   = t_step_act;

		// send data to Autopilot
		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.telemetry_send_refresh_rate) == 0)
		{
			fill_data_for_tranmission_to_LAT_AP(t,latitude_point,longitude_point,Alt,V_bd_ins ,V_ned_ins,ax_bd_ins,Body_rate_bf_ins,attitude);
			Send_data_to_GNC(fd_serial_gnc);
		}

		
		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.xplane_sil_refresh_rate) == 0)
		{
			/* ---------- single-shot latch block (paste into your 100 Hz if-block) ---------- */

			bool methodflag = 0; // true = Direct, false = VEHX

			if (methodflag==1) {
					/* Direct method: read X-Plane UDP RREF packets directly */
								/* Read NED from your existing data structure (these must be available in scope) */
				float local_ned_x = s_gnc_parsed_data.pos_ned[0];
				float local_ned_y = s_gnc_parsed_data.pos_ned[1];
				float local_ned_z = s_gnc_parsed_data.pos_ned[2];

				printf("XPLANE NED: %f %f %f\n", local_ned_x, local_ned_y, local_ned_z);

				/* Convert NED -> EUS (X+ = East, Y+ = Up, Z+ = South) */
				float local_eus_x = local_ned_y;
				float local_eus_y = -local_ned_z;
				float local_eus_z = -local_ned_x;

				/* Persistent state for single-shot RREF read */
				static int udp_sock = -1;
				static int subscribed = 0;
				static int grabbed = 0;            /* becomes 1 after first packet stored */
				static struct sockaddr_in xp_addr = {0};

				/* latched (first-packet) values - persistent */
				static float local_x_1 = NAN;
				static float local_y_1 = NAN;
				static float local_z_1 = NAN;

				/* bias values you want to use later (persistent) */
				static float bias_x = 0.0f;
				static float bias_y = 0.0f;
				static float bias_z = 0.0f;
				
				/* one-time socket creation */
				if (udp_sock == -1) {
					
					udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
					printf("Created UDP socket: %d\n", udp_sock);
					if (udp_sock >= 0) {
						struct sockaddr_in bind_addr = {0};
						bind_addr.sin_family = AF_INET;
						bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
						bind_addr.sin_port = htons(0);   /* any local port */
						bind(udp_sock, (struct sockaddr*)&bind_addr, sizeof(bind_addr));
						int f = fcntl(udp_sock, F_GETFL, 0);
						fcntl(udp_sock, F_SETFL, f | O_NONBLOCK); /* non-blocking recvfrom */
						xp_addr.sin_family = AF_INET;
						xp_addr.sin_port   = htons(49000);
						inet_pton(AF_INET, "172.20.96.1", &xp_addr.sin_addr);			
						
					} else {
						printf(stderr, "Failed to create UDP socket");
						/* socket creation failed - handle as you prefer */
					}
				}


				/* send subscriptions once (idx=1,2,3) */
				if (!subscribed && udp_sock >= 0) {
					int freq = 50;
					char pkt[413];
					

					memset(pkt,0,sizeof(pkt));
					memcpy(pkt,"RREF\0",5);
					memcpy(pkt+5,&freq,4);
					int idx = 1; memcpy(pkt+9,&idx,4);
					strncpy(pkt+13,"sim/flightmodel/position/local_x",400);
					sendto(udp_sock, pkt, sizeof(pkt), 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr));

					memset(pkt,0,sizeof(pkt));
					memcpy(pkt,"RREF\0",5);
					memcpy(pkt+5,&freq,4);
					idx = 2; memcpy(pkt+9,&idx,4);
					strncpy(pkt+13,"sim/flightmodel/position/local_y",400);
					sendto(udp_sock, pkt, sizeof(pkt), 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr));

					memset(pkt,0,sizeof(pkt));
					memcpy(pkt,"RREF\0",5);
					memcpy(pkt+5,&freq,4);
					idx = 3; memcpy(pkt+9,&idx,4);
					strncpy(pkt+13,"sim/flightmodel/position/local_z",400);
					sendto(udp_sock, pkt, sizeof(pkt), 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr));
					subscribed = 1;
				}

				/* If we've already grabbed the first packet, skip receiving */
				if (grabbed) {
					/* bias_x, bias_y, bias_z (and local_x_1 etc.) are available for use here */
				} 
				
				else if (udp_sock >= 0) {
					
					/* try to receive exactly once (non-blocking). on success, parse whole packet and latch */
					unsigned char buf[1500];
					struct sockaddr_in from; socklen_t fromlen = sizeof(from);
					int n = recvfrom(udp_sock, (char*)buf, sizeof(buf), 0, (struct sockaddr*)&from, &fromlen);
					
					if (n > 0 && n >= 5 && memcmp(buf, "RREF,", 5) == 0) {
						int off = 5;
						int have_x = 0, have_y = 0, have_z = 0;
						printf("Code is here: Received RREF packet with %d bytes\n", n);
						/* reset latched storage to detect missing indices in this packet */
						local_x_1 = NAN; local_y_1 = NAN; local_z_1 = NAN;

						while (off + 8 <= n) {
							int idx; float val;
							memcpy(&idx, buf + off + 0, 4);
							memcpy(&val, buf + off + 4, 4);
							off += 8;
							printf("RREF idx=%d val=%.3f\n", idx, val);
							if (idx == 1) { local_x_1 = val; have_x = 1; }
							else if (idx == 2) { local_y_1 = val; have_y = 1; }
							else if (idx == 3) { local_z_1 = val; have_z = 1; }
						}

						/* compute bias only after parsing the whole packet.
						require at least X and Y to be present (change condition if you need Z too) */
						if (have_x && have_y) {
							bias_x = local_eus_x - local_x_1;
							bias_y = local_eus_y - local_y_1;
							bias_z = have_z ? (local_eus_z - local_z_1) : 0.0f;

							/* latched the first packet values; socket no longer needed */
							grabbed = 1;
							close(udp_sock);
							udp_sock = -2; /* mark closed; ensures no further activity */

							/* optional: one-line confirmation (remove if you don't want prints) */
							printf("Latched first RREF: local_x_1=%.3f  local_y_1=%.3f  local_z_1=%.3f\n",
								local_x_1, local_y_1, local_z_1);
							printf("Computed bias: bias_x=%.3f  bias_y=%.3f  bias_z=%.3f\n",
								bias_x, bias_y, bias_z);
						} else {
							/* this packet didn't contain both X and Y: ignore and wait for next packet */
						}
					}
					/* if n <= 0, no data available yet (EAGAIN/EWOULDBLOCK) or error - do nothing this iteration */
				}

				/* After this block:
				- use bias_x, bias_y, bias_z anywhere below in your code (they persist).
				- this receive/subscription logic will not run again after the first successful packet is latched.
				*/
				/* ------------------------------------------------------------------------------------- */


							/* persistent send-only socket (created once) */
							/* persistent send-only socket (created once) */
				/* persistent send-only socket (created once) */
				static int send_sock = -1;
				if (send_sock == -1) {
					send_sock = socket(AF_INET, SOCK_DGRAM, 0);
					if (send_sock >= 0) {
						printf("Created send UDP socket: %d\n", send_sock);
					} else {
						perror("Failed to create send socket");
					}
				}

				/* Only run the sending logic if we've latched bias (grabbed==1) */
				if (grabbed && send_sock >= 0) {
					/* --- Compute final values for this iteration --- */
					float final_x = local_eus_x + bias_x;
					float final_y = local_eus_y + bias_y;
					float final_z = local_eus_z + bias_z;

					/* --- Send DREF packets - MUST be exactly 509 bytes each --- */
					char dpk[509];  // Fixed size for DREF packets
					
					/* 1) Set override_planepath = 1.0 (enable external planepath override) */
					memset(dpk, 0, sizeof(dpk));  // Clear entire packet
					memcpy(dpk, "DREF\0", 5);     // 5-byte header including null
					float override_val = 1.0f;
					memcpy(dpk + 5, &override_val, 4);  // 4-byte float at offset 5
					strcpy(dpk + 9, "sim/operation/override/override_planepath[0]");  // String at offset 9
					// Packet is already zero-padded to 509 bytes by memset
					
					if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
						perror("Failed to send override packet");
					}

					/* 2) Send local_x */
					memset(dpk, 0, sizeof(dpk));  // Clear entire packet
					memcpy(dpk, "DREF\0", 5);     // 5-byte header including null
					memcpy(dpk + 5, &final_x, 4); // 4-byte float at offset 5
					strcpy(dpk + 9, "sim/flightmodel/position/local_x");  // String at offset 9
					
					if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
						perror("Failed to send local_x packet");
					}

					/* 3) Send local_y */
					memset(dpk, 0, sizeof(dpk));  // Clear entire packet
					memcpy(dpk, "DREF\0", 5);     // 5-byte header including null
					final_y = final_y;
					memcpy(dpk + 5, &final_y, 4); // 4-byte float at offset 5
					strcpy(dpk + 9, "sim/flightmodel/position/local_y");  // String at offset 9
					
					if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
						perror("Failed to send local_y packet");
					}

					/* 4) Send local_z */
					memset(dpk, 0, sizeof(dpk));  // Clear entire packet
					memcpy(dpk, "DREF\0", 5);     // 5-byte header including null
					memcpy(dpk + 5, &final_z, 4); // 4-byte float at offset 5
					strcpy(dpk + 9, "sim/flightmodel/position/local_z");  // String at offset 9
					
					if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
						perror("Failed to send local_z packet");
					}



				float dt = 1.0/(s_task_scheduler.xplane_sil_refresh_rate);
								/* 5) Send roll (phi) */
				memset(dpk, 0, sizeof(dpk));
				memcpy(dpk, "DREF\0", 5);
				float roll_final =  s_gnc_parsed_data.roll* (180.0f/3.1415f); // convert degrees to radians
				static float roll_final_last = 0.0f;
				
				roll_final_last = roll_final_last +  (dt/(dt+(1.0/(2.0*3.1415*10.0))))*(roll_final - roll_final_last); // simple low pass filter with 5 Hz cutoff
				roll_final_last = roll_final;

				memcpy(dpk + 5, &roll_final, 4);  // float roll angle in deg
				strcpy(dpk + 9, "sim/flightmodel/position/phi");
				if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
					perror("Failed to send roll packet");
				}

				printf("Roll sent to X-Plane: %.3f radians\n", s_gnc_parsed_data.roll);

			
				/* 6) Send pitch (theta) */
				memset(dpk, 0, sizeof(dpk));
				memcpy(dpk, "DREF\0", 5);
				float pitch_final=  s_gnc_parsed_data.pitch* (180.0f/3.1415f);
				static float pitch_final_last = 0.0f;

				pitch_final = pitch_final_last + (dt/(dt+(1.0/(2.0*3.1415*10.0))))*(pitch_final - pitch_final_last); // simple low pass filter with 5 Hz cutoff
				pitch_final_last = pitch_final;

				memcpy(dpk + 5, &pitch_final, 4); // float pitch angle in deg
				strcpy(dpk + 9, "sim/flightmodel/position/theta");
				if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
					perror("Failed to send pitch packet");
				}

				/* 7) Send yaw (psi) */
				memset(dpk, 0, sizeof(dpk));
				memcpy(dpk, "DREF\0", 5);
				float yaw_final=  s_gnc_parsed_data.yaw* (180.0f/3.1415f);
				memcpy(dpk + 5, &yaw_final, 4);   // float yaw angle in deg
				strcpy(dpk + 9, "sim/flightmodel/position/psi");
				if (sendto(send_sock, dpk, 509, 0, (struct sockaddr*)&xp_addr, sizeof(xp_addr)) != 509) {
					perror("Failed to send yaw packet");
				}


					/* Debug output (optional - remove in production) */
					//printf("Sent 4 DREF packets (509 bytes each): X=%.3f Y=%.3f Z=%.3f\n", final_x, final_y, final_z);
				}


				/* ---------------------------------------------------------------------------------- */
							

				
			} else {
					/* VEHX method: use NED from your existing data structure */

					/* ================= VEHX: direct copy-paste block (no external socket needed) ================= */

				/* Configure destination: set IP to your X-Plane machine.
				To broadcast on LAN, set XP_VIS_IP = "255.255.255.255". */
				static const char *XP_VIS_IP   = "172.20.96.1";
				static const uint16_t XP_VIS_PORT = 49000;

				/* One-time socket & address for VEHX sending */
				static int vehx_sock = -1;
				static struct sockaddr_in vehx_addr;
				static int vehx_addr_inited = 0;

				if (vehx_sock == -1) {
					vehx_sock = socket(AF_INET, SOCK_DGRAM, 0);
					if (vehx_sock < 0) {
						perror("VEHX socket()");
					} else {
						/* Enable broadcast if using a broadcast IP */
						if (strcmp(XP_VIS_IP, "255.255.255.255") == 0 || strstr(XP_VIS_IP, ".255") != NULL) {
							int one = 1;
							if (setsockopt(vehx_sock, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one)) != 0) {
								perror("VEHX setsockopt(SO_BROADCAST)");
							}
						}
					}
				}

				if (!vehx_addr_inited) {
					memset(&vehx_addr, 0, sizeof(vehx_addr));
					vehx_addr.sin_family = AF_INET;
					vehx_addr.sin_port   = htons(XP_VIS_PORT);
					if (inet_pton(AF_INET, XP_VIS_IP, &vehx_addr.sin_addr) != 1) {
						fprintf(stderr, "VEHX inet_pton failed for IP %s\n", XP_VIS_IP);
					} else {
						vehx_addr_inited = 1;
					}
				}

				/* Proceed only if socket/address are ready */
				if (vehx_sock >= 0 && vehx_addr_inited) {

					/* --- Build VEHX payload from your globals --- 
					Assumptions (change if your units differ):
						- s_gnc_parsed_data.lat/lon: int degrees × 1e7  -> divide by 1e7
						- s_gnc_parsed_data.alt    : millimetres         -> divide by 1000.0 to meters
						- roll/pitch/yaw           : radians             -> convert to degrees
					*/
					const float RAD2DEG = 57.29577951308232f;

					/* Optional simple 10 Hz low-pass like your DREF code */
					static float roll_lp = 0.0f, pitch_lp = 0.0f, yaw_lp = 0.0f;
					float dt = 1.0f / (float)(s_task_scheduler.xplane_sil_refresh_rate > 0 ?
											s_task_scheduler.xplane_sil_refresh_rate : 100);
					const float cutoff_hz = 10.0f;
					const float tau = 1.0f / (2.0f * 3.14159265358979323846f * cutoff_hz);
					const float alpha = dt / (dt + tau);

					/* Convert angles */
					float roll_deg  = s_gnc_parsed_data.roll  * RAD2DEG;
					float pitch_deg = s_gnc_parsed_data.pitch * RAD2DEG;
					float yaw_deg   = s_gnc_parsed_data.yaw   * RAD2DEG;

					roll_lp  = roll_lp  + alpha * (roll_deg  - roll_lp);
					pitch_lp = pitch_lp + alpha * (pitch_deg - pitch_lp);
					yaw_lp   = yaw_lp   + alpha * (yaw_deg   - yaw_lp);

					/* LLA */
					double dat_lat = (double)s_gnc_parsed_data.lat / 1e7;     /* degrees */
					double dat_lon = (double)s_gnc_parsed_data.lon / 1e7;     /* degrees */
					double dat_ele = (double)s_gnc_parsed_data.alt / 100.0 ;  /* meters MSL */

					/* VEHX fields */
					int32_t plane_idx     = 0;          /* 0 = main player aircraft */
					float   veh_psi_true  = yaw_lp;     /* heading true, deg */
					float   veh_the       = pitch_lp;   /* pitch, deg */
					float   veh_phi       = roll_lp;    /* roll, deg */

					/* Pack exactly: "VEHX\0" + int32 + 3*double + 3*float = 45 bytes */
					unsigned char vehx_pkt[45];
					memset(vehx_pkt, 0, sizeof(vehx_pkt));

					/* 5-byte marker */
					vehx_pkt[0] = 'V'; vehx_pkt[1] = 'E'; vehx_pkt[2] = 'H'; vehx_pkt[3] = 'X'; vehx_pkt[4] = '\0';

					/* int32 plane index at +5 */
					memcpy(vehx_pkt + 5,  &plane_idx, 4);

					/* doubles at +9, +17, +25 */
					memcpy(vehx_pkt + 9,  &dat_lat,  sizeof(double));
					memcpy(vehx_pkt + 17, &dat_lon,  sizeof(double));
					memcpy(vehx_pkt + 25, &dat_ele,  sizeof(double));

					/* floats at +33, +37, +41 (psi, the, phi) */
					memcpy(vehx_pkt + 33, &veh_psi_true, sizeof(float));
					memcpy(vehx_pkt + 37, &veh_the,      sizeof(float));
					memcpy(vehx_pkt + 41, &veh_phi,      sizeof(float));

					/* Send */
					ssize_t sent = sendto(vehx_sock, (const char*)vehx_pkt, sizeof(vehx_pkt), 0,
										(struct sockaddr*)&vehx_addr, sizeof(vehx_addr));
					if (sent != (ssize_t)sizeof(vehx_pkt)) {
						perror("VEHX sendto failed");
					}
				}
				/* ================= end VEHX block ================= */


				
				
			}

			



		}


		// receive data from Autopilot 
		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.telemetry_receive_refresh_rate) == 0) 
		{
			//rx_bytes_count_temp = SIO_read(PORT0, rx_data_temp_buffer,sizeof(s_gnc_out) - rx_bytes_count);  
			receive_data_from_GNC(fd_serial_gnc,serial0.data_buffer);
			process_received_message_gnc(&serial0, sizeof(s_gnc_parsed_data),&s_gnc_parsed_data);
			v_update_states_via_ardu();

			if (s_gnc_parsed_data.ardu_home_set_done ==1)
			{
				s_send_param_100hz_lat.set_home =0;
			}
		}

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.battery_dynamics_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) 
		{
			battery_dynamics(); 
		}

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.fdm_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) 
		{
			v_PWM_RPM_Data_Fill();
			v_update_thrust_torque(); 
		}

#ifndef MOTOR_IN_LOOP
		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.esc_dynamics_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) 
		{	
			// printf("ESC dynamics file - PWM values:\n");
			// for (int i = 0; i < sizeof(pwm_in)/sizeof(pwm_in[0]); i++) {
			// 	printf("PWM in[%d]: %d, PWM out[%d]: %d\n", i, pwm_in[i], i, pwm_out_esc[i]);
			// }
			// memmove(pwm_out_esc,pwm_in,sizeof(pwm_in));

			esc_dynamics();
			// 			printf("ESC dynamics file - PWM values:\n");
			// for (int i = 0; i < sizeof(pwm_in)/sizeof(pwm_in[0]); i++) {
			// 	printf("PWM in[%d]: %d, PWM out[%d]: %d\n", i, pwm_in[i], i, pwm_out_esc[i]);
			// }
			// memmove(pwm_out_esc,pwm_in,sizeof(pwm_in));
		}
#ifndef XPLANE_IN_LOOP
			/*	comment ROTOR and Actuator dynamics if we enable x-plane UDP simulation */
#endif

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.actuator_dynamics_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) 
		{
			Actuator_dynamics(t_step_act);
		}

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.rotor_dynamics_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) 
		{
			rotor_dynamics(t_step_rot); // BLDC motor delay dynamics
		}
#else
			motor_in_loop_thrust_genrtr();
#endif


#ifdef XPLANE_IN_LOOP
			if ((loop%10) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 ))
			{
				fn_recv_frm_xplane_udp();

				if(xp_states.xp_recv_valid ==1 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) // will be always 1 , can be removed
				{
					fn_xp_fill_xp_states();
					fn_xp_fill_ideal_pls(ideal_plane_state,&latitude_point , &longitude_point , &Alt);
					lat_long_to_xy( latitude_point, longitude_point, Alt,ideal_plane_state + 9);
				}
			}
#endif

#ifndef XPLANE_IN_LOOP

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.fdm_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 ))
		{
			rk4(ideal_plane_state, t ,t_step_plant, acc_real_plant);  // calling 6 DOF
			ideal_plane_state[6] = Angle_Ranges(ideal_plane_state[6] * 57.2958)/57.2958;// limiting phi <0 -- -180, 0 -- 180>
			ideal_plane_state[7] = Angle_Ranges(ideal_plane_state[7] * 57.2958)/57.2958;// limiting theta <0 - -180, 0 -- 180>
			ideal_plane_state[8] = Angle_Ranges(ideal_plane_state[8] * 57.2958)/57.2958;// limiting psi <0 -- -180, 0 -- 180>

			v_update_vehicle_states(ideal_plane_state);

		}
#endif

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.pseudo_ins_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1)) // 100Hz
		{
			pseudo_INS(t, ideal_plane_state, Ins_states, acc_real_plant, &latitude_point, &longitude_point, &Alt, V_bd_ins, V_ned_ins, ax_bd_ins, Body_rate_bf_ins, attitude, t_step_ins);
		}
#ifdef XPLANE_IN_LOOP
			fn_send_to_xplane_udp();
#endif
#ifdef XPLANE_IN_LOOP_VISUALISATION
			fn_send_to_xplane_rk4_udp();
#endif
			
		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.fdm_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) // 100Hz
		{
			v_Ins_State_Plant_Out_Fill(latitude_point, longitude_point, Alt, V_bd_ins, V_ned_ins, ax_bd_ins, Body_rate_bf_ins, attitude);
			
			v_fill_lla_to_vehicle_state(latitude_point, longitude_point, Alt);

			Fill_Plant_Data_for_Transmition();

			v_fill_data_out_for_socket(t, ideal_plane_state, V_bd_ins, ax_bd_ins, Body_rate_bf_ins, attitude);

		}

		if (loop % (s_task_scheduler.main_loop_refresh_rate/s_task_scheduler.data_out_socket_refresh_rate) == 0 && (s_gnc_parsed_data.ardu_home_set_done ==1 )) // 100Hz
		{
			// v_send_data_to_client_via_tcp_float(ideal_plane_state);
			// v_data_out_socket_udp();
		}

			 //printf("t = %f,  loop_time_dt = %d, t_step_plant = %f,  delay_ns = %d,  loop = %d\n",t,loop_time_dt,t_step_plant,delay_ns,loop);
			loop = loop + 1;
	}
}



void v_fill_data_out_for_socket(double_t t,float ideal_plane_state[15],float V_bd_ins[3] ,float ax_bd_ins[3],float Body_rate_bf_ins[3],float attitude[3])
{

	data_out_socket_arr[0] = (float)t;  /* 1.plant time --- this is plant related variable only*/

	data_out_socket_arr[1] = time_gnc;  /* 2. TIME from gnc --- from gnc receiving */

	data_out_socket_arr[2] = V_bd_ins[0] * 57.2958;//u
	data_out_socket_arr[3] =  *((float*)(&rx_data_final_buffer[14]));
	data_out_socket_arr[4] = V_bd_ins[1] * 57.2958;//v
	data_out_socket_arr[5] =  *((float*)(&rx_data_final_buffer[18]));
	data_out_socket_arr[6] = V_bd_ins[2] * 57.2958;//w
	data_out_socket_arr[7] =  *((float*)(&rx_data_final_buffer[22]));

	data_out_socket_arr[8] =  Body_rate_bf_ins[0] * 57.2958;//p
	data_out_socket_arr[9] =   *((float*)(&rx_data_final_buffer[26]));
	data_out_socket_arr[10] = Body_rate_bf_ins[1] * 57.2958;//q
	data_out_socket_arr[11] =  *((float*)(&rx_data_final_buffer[30]));
	data_out_socket_arr[12] = Body_rate_bf_ins[2] * 57.2958;//r
	data_out_socket_arr[13] =  *((float*)(&rx_data_final_buffer[34]));

	data_out_socket_arr[14] = attitude[0] * 57.2958;//phi
	data_out_socket_arr[15] = *((float*)(&rx_data_final_buffer[38]));
	data_out_socket_arr[16] = attitude[1] * 57.2958;//theta
	data_out_socket_arr[17] = *((float*)(&rx_data_final_buffer[42]));
	data_out_socket_arr[18] = attitude[2] * 57.2958;//psi
	data_out_socket_arr[19] = *((float*)(&rx_data_final_buffer[46]));

	data_out_socket_arr[20] = ideal_plane_state[9] * 57.2958;//x
	data_out_socket_arr[21] = *((float*)(&rx_data_final_buffer[50]));
	data_out_socket_arr[22] = ideal_plane_state[10] * 57.2958;//y
	data_out_socket_arr[23] = *((float*)(&rx_data_final_buffer[54]));
	data_out_socket_arr[24] = ideal_plane_state[11] * 57.2958;//z
	data_out_socket_arr[25] = *((float*)(&rx_data_final_buffer[58]));

	data_out_socket_arr[26] = ax_bd_ins[0];
	data_out_socket_arr[27] = ax_bd_ins[1];
	data_out_socket_arr[28] = ax_bd_ins[2];
}




uint16_t fletcher16_checksum(const uint8_t *data, size_t len)
{
	uint32_t c0 = 0, c1 = 0;
	unsigned int i;
	for (i = 0; i < len; ++i)
	{
		c0 = c0 + *data++;
		c1 = c1 + c0;
	}
	c0 = c0 % 255;
	c1 = c1 % 255;
	return (c1 << 8 | c0);
}


void init_common_variable()
{

#ifdef Coax_Hexa_H_sym
#endif

#ifdef 	Quad_H
	v_param_init_fwv();
#endif

#ifdef Quadplane
	v_param_init_fwv();
#endif

#ifdef Octa
#endif

#ifdef EQUINOX
 v_param_init_Equinox();
#endif


	// ESC Model high level params
	delay_array_length_pwm = (int)(1000.0*0.01f) ; // delay_array_length =  (int)(Plant_freq*delay_in_seconds)

	// Servo pwm model high level params
	delay_array_length_pwm_servo = (int)(1000.0*0.01f);// delay_array_length =  (int)(Plant_freq*delay_in_seconds)

	// Sensor Model high level params
	delayed_ins_use    = 0; // used in old pseudo ins code, need to delete it
	flag_sensor_input_delay   = 0 ;
	flag_sensor_input_inacc   = 0 ;
	flag_sensor_input_hfnoise = 0 ;
	delay_array_length_pseuso_ins = (int)(1000.0*0.1f) ;  // delay_array_length =  (int)(Plant_freq*delay_in_seconds)


	// Sensor Model low level params
	fn_sensor_initialise_pseudo_ins();

	b1_inv = 1.0f/b1;
	d_by_b = d1*b1_inv;

#ifdef Quadplane
	b1_fwv_inv = 1.0/b1_fwv;
	d_by_b_fwv = d1_fwv*b1_fwv_inv;
#endif

	// UAV Inertias
	c0 = Ix * Iz -(Ixz * Ixz);
	c1 = Ixz * (Ix - Iy + Iz)/c0;
	c2 = (Iz * (Iz - Iy) + (Ixz * Ixz))/c0;
	c3 = Iz/c0;
	c4 = Ixz/c0;
	//c5=(Iz-Ix)/c0;
	c5 = (Iz - Ix)/Iy;// changed on 24 April 2021
	c6 = Ixz/Iy;
	c7 = ((Ix - Iy) * Ix +(Ixz * Ixz))/c0;
	c8 = Ix/c0;
	c3_inv = 1.0/c3;
	c8_inv = 1.0/c8;

	// sets DOF of vehicle
	v_init_vehicle_states();

	// Ground param init
	v_ground_model_param_init();

	// dynamic models init
	v_param_init_esc_dynamics();
	v_param_init_battery_dynamics();
	v_param_init_rotor();

	// Wind param init
	v_param_init_wind();

	// Simulation runs in real time for (t1-t) seconds
	t = 0.0;
	t1 = 10.0f * 24.0f * 60.0f * 60.0f; // 10 days
}

void init_plant()
{
	Configure_rotor_geometry();

	flg_sitl_mode = 0; // OBC in loop
#ifdef XPLANE_IN_LOOP
	flg_sitl_mode =1; // Xplane
#endif

	t_step_plant = 0.001;
	t_step_rot = 0.001;
	t_step_act = 0.001;
	t_step_ins = 0.001;

#ifdef XPLANE_IN_LOOP
	fn_xplane_udp_open();
	fn_xplane_init();
#endif

#ifdef XPLANE_IN_LOOP_VISUALISATION
	fn_xplane_udp_open();
#endif
}

void fn_sensor_initialise_pseudo_ins()
{
	sensor_accuracy.phi   = 2.0f/57.3f; // in rad
	sensor_accuracy.theta = 2.0f/57.3f;
	sensor_accuracy.psi   = 2.0f/57.3f;
	sensor_accuracy.p     = 3.2f/57.3f; // in rad/sec
	sensor_accuracy.q     = 3.2f/57.3f;
	sensor_accuracy.r     = 3.2f/57.3f;
	sensor_accuracy.u     = 2.2f;  // in m/sec
	sensor_accuracy.v     = 0.2f;
	sensor_accuracy.w     = 0.2f;
	sensor_accuracy.lat   =  0.0000001f; // in degrees
	sensor_accuracy.longt = 0.0000001f;
	sensor_accuracy.z     = 2.1f;       // in m
	sensor_accuracy.ax    = 0.05f; // in m/sec^2
	sensor_accuracy.ay    = 0.05f;
	sensor_accuracy.az    = 0.05f;



	sensor_inacc_lpff.phi   = (1.0/(2.0*PI*10.0));   // in secs
	sensor_inacc_lpff.theta = (1.0/(2.0*PI*10.0));
	sensor_inacc_lpff.psi   = (1.0/(2.0*PI*10.0));
	sensor_inacc_lpff.p     = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.q     = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.r     = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.u     = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.v     = (1.0/(2.0*PI*5.0));
	sensor_inacc_lpff.w     = (1.0/(2.0*PI*5.0));
	sensor_inacc_lpff.lat   = (1.0/(2.0*PI*1.0));
	sensor_inacc_lpff.longt = (1.0/(2.0*PI*1.0));
	sensor_inacc_lpff.z     = (1.0/(2.0*PI*1.0));
	sensor_inacc_lpff.ax    = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.ay    = (1.0/(2.0*PI*20.0));
	sensor_inacc_lpff.az    = (1.0/(2.0*PI*20.0));


	sensor_noise_hf_amp.phi 	= 0.5/57.3f;
	sensor_noise_hf_amp.theta 	= 0.5/57.3f;
	sensor_noise_hf_amp.psi 	= 0.5/57.3f;
	sensor_noise_hf_amp.p 		= 5.1/57.3f;
	sensor_noise_hf_amp.q 		= 5.1/57.3f;
	sensor_noise_hf_amp.r 		= 5.1/57.3f;
	sensor_noise_hf_amp.u		= 0.2;
	sensor_noise_hf_amp.v 		= 0.05;
	sensor_noise_hf_amp.w 		= 0.05;
	sensor_noise_hf_amp.lat 	= 0.0000000001f;
	sensor_noise_hf_amp.longt 	= 0.0000000001f;
	sensor_noise_hf_amp.z 		= 0.05;
	sensor_noise_hf_amp.ax 		= 0.05;
	sensor_noise_hf_amp.ay 		= 0.05;
	sensor_noise_hf_amp.az 		= 0.05;



	sensor_hf_noise_lpff.phi   = (1.0f/(2.0f*PI*200.0));   // in secs
	sensor_hf_noise_lpff.theta = (1.0/(2.0*PI*200.0));
	sensor_hf_noise_lpff.psi   = (1.0/(2.0*PI*200.0));
	sensor_hf_noise_lpff.p     = (1.0/(2.0*PI*400.0));
	sensor_hf_noise_lpff.q     = (1.0/(2.0*PI*400.0));
	sensor_hf_noise_lpff.r     = (1.0/(2.0*PI*400.0));
	sensor_hf_noise_lpff.u     = (1.0/(2.0*PI*100.0));
	sensor_hf_noise_lpff.v     = (1.0/(2.0*PI*100.0));
	sensor_hf_noise_lpff.w     = (1.0/(2.0*PI*100.0));
	sensor_hf_noise_lpff.lat   = (1.0/(2.0*PI*10.0));
	sensor_hf_noise_lpff.longt = (1.0/(2.0*PI*10.0));
	sensor_hf_noise_lpff.z     = (1.0/(2.0*PI*20.0));
	sensor_hf_noise_lpff.ax    = (1.0/(2.0*PI*50.0));
	sensor_hf_noise_lpff.ay    = (1.0/(2.0*PI*50.0));
	sensor_hf_noise_lpff.az    = (1.0/(2.0*PI*50.0));
}

void v_Ins_State_Plant_Out_Fill(float latitude_point, float longitude_point,float Alt,float V_bd_ins[] ,float V_ned_ins[],float ax_bd_ins[],float Body_rate_bf_ins[],float attitude[])
{
	ins_state_plant_out.latitude     = latitude_point;// send to gnc in deg
	ins_state_plant_out.longitude    = longitude_point;
	ins_state_plant_out.Alt          = Alt;

	ins_state_plant_out.V_bd_ins[0]  = V_bd_ins[0];
	ins_state_plant_out.V_bd_ins[1]  = V_bd_ins[1];
	ins_state_plant_out.V_bd_ins[2]  = V_bd_ins[2];

	ins_state_plant_out.V_ned_ins[0] = V_ned_ins[0];
	ins_state_plant_out.V_ned_ins[1] = V_ned_ins[1];
	ins_state_plant_out.V_ned_ins[2] = V_ned_ins[2];

	ins_state_plant_out.ax_bd_ins[0] = ax_bd_ins[0];
	ins_state_plant_out.ax_bd_ins[1] = ax_bd_ins[1];
	ins_state_plant_out.ax_bd_ins[2] = ax_bd_ins[2];

	ins_state_plant_out.Body_rate_bf_ins[0] = Body_rate_bf_ins[0];
	ins_state_plant_out.Body_rate_bf_ins[1] = Body_rate_bf_ins[1];
	ins_state_plant_out.Body_rate_bf_ins[2] = Body_rate_bf_ins[2];

	ins_state_plant_out.attitude[0] = attitude[0];// + (powf(-1.0,rand())*(0.00/57.3));
	ins_state_plant_out.attitude[1] = attitude[1];// + (powf(-1.0,rand())*(0.00/57.3));
	ins_state_plant_out.attitude[2] = attitude[2];// + (powf(-1.0,rand())*(0.00/57.3));
}

void v_PWM_RPM_Data_Fill()
{
	int j_memove = 0;
	int i_memove = 0;

	for ( i_memove = 0; i_memove < (quad_num_motors + fwv_motors); i_memove++)
	{
		// Older definition for all other planes apart from Equinox
		pwm_in[i_memove] = *((uint16_t*)(&rx_data_final_buffer[62 + j_memove]));
		
		#ifdef EQUINOX
		//pwm_in[i_memove] = s_gnc_parsed_data.motor_cmd[i_memove];
		// printf("pwm_in[%d] = %d\n", i_memove, pwm_in[i_memove]); // Print PWM input values
		#endif

#ifdef MOTOR_IN_LOOP
		gnc_rpm_in[i_memove] = *((uint16_t*)(&rx_data_final_buffer[(sizeof(s_gnc_out)-10) + j_memove]));
#endif

		if(pwm_in[i_memove] > 800 && pwm_in[i_memove] < 2200)
		{
			pwm_old[i_memove] = pwm_in[i_memove];
		}
		else
		{
			pwm_in[i_memove] = pwm_old[i_memove];
		}

		j_memove = j_memove + 2;
	}                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             

	for ( i_memove = 0; i_memove <num_actuator; i_memove++)
	{
		pwm_in_servo[i_memove] = *((uint16_t*)( &rx_data_final_buffer[62 + j_memove]));

		#ifdef EQUINOX
		//pwm_in_servo[i_memove] = s_gnc_parsed_data.actuator_cmd[i_memove];
        #endif

		j_memove = j_memove + 2;
	}
}

_Bool Find_Header_Sync(unsigned short *i_sync,int loop_no)
{
	_Bool headers_found = 0;

	while(*i_sync < (rx_bytes_count - 1))    /* while loop run until the header found or data completed */
	{
		if((rx_data_buffer[*i_sync] == 0x70U) && (rx_data_buffer[(*i_sync)+1] == 0x52U))	/* Condition to find the Header bytes */
		{
			headers_found = 1;								/* Header bytes found*/
			printf("t : %f ...loop :%d found the headers \n", t,loop_no);
			break;
		}
		else						/* when header bytes not found it will increase the i_sync count */
		{
			(*i_sync)++;
		}
	}
	return headers_found;
}

int Check_data_Checksum()
{
	int checksum_correct = 0U;

	s_gnc_out.gnc_out_Checksum = fletcher16_checksum(&(rx_data_buffer[2]),sizeof(s_gnc_out)-4);
	if(s_gnc_out.gnc_out_Checksum == *(uint16_t *)(&rx_data_buffer[sizeof(s_gnc_out)-2]))
	{
		checksum_correct = 1;
		memcpy(rx_data_final_buffer,rx_data_buffer ,sizeof(s_gnc_out));	/* If the checksum is correct then copy the data from the to the rx_data_final_buffer */
	}
	else
	{
		checksum_correct = 0;
		printf(" Check sum is wrong... Going for another loop data \n ");
	}

	return checksum_correct;
}



int UART_PORT_Check()
{
	int ret = 0;

	//ret = SIO_open(PORT0, BAUD921600, DATABIT_8, STOPBIT_1, PAR_NO); // GNC
	ret = SIO_open(PORT0, BAUD460800, DATABIT_8, STOPBIT_1, PAR_NO); // GNC

	if (ret < 0)
	{
		printf("Failed to open read port:%d\n", ret);
		return 0;
	}
	else if (ret > 0)
	{
		printf("Opened serial port successfully\n");
	}

	return 1;
}

void v_Ideal_Plane_State_Fill(float V_bd_ins[],float Body_rate_bf_ins[],float pos[])
{

	ideal_plane_state[0] = V_bd_ins[0];
	ideal_plane_state[1] = V_bd_ins[1];
	ideal_plane_state[2] = V_bd_ins[2];

	ideal_plane_state[3] = Body_rate_bf_ins[0];
	ideal_plane_state[4] = Body_rate_bf_ins[1];
	ideal_plane_state[5] = Body_rate_bf_ins[2];

	ideal_plane_state[6] = ins_state_plant_out.attitude[0] ;
	ideal_plane_state[7] = ins_state_plant_out.attitude[1] ;
	ideal_plane_state[8] = ins_state_plant_out.attitude[2] ;

	ideal_plane_state[9]  = pos[0];
	ideal_plane_state[10] = pos[1];
	ideal_plane_state[11] = pos[2];
}

void v_INS_States_Fill(float V_ned_ins[], float attitude[])
{
	Ins_states[0] 	= V_ned_ins[0];
	Ins_states[1] 	= V_ned_ins[1];
	Ins_states[2] 	= V_ned_ins[2];
	Ins_states[3] 	= attitude[0];
	Ins_states[4]	= attitude[1];
	Ins_states[5] 	= attitude[2];
}

void  Print_Transmitting_Data()
{
	memcpy(tx_data_init,&s_plant_tx_data,sizeof(s_plant_tx_data));

	for(int i = 0; i < sizeof(s_plant_tx_data); i++)
		printf("%x ", tx_data_init[i]);
	printf("\n");
}

void Fill_Plant_Data_for_Transmition()
{
	/*  Filling the 1000Hz structure to send the data to the gnc */
	memcpy(&s_send_param_1000hz, tx_hdr, 2);

	s_send_param_1000hz.msg_length	= sizeof(s_send_param_1000hz) - 2;
	s_send_param_1000hz.msg_ID		= 0xA1;

	memcpy(&s_send_param_1000hz.time, &t, 4);
	memcpy(&s_send_param_1000hz.accel_bd_ins, &ins_state_plant_out.ax_bd_ins, 24);

	s_send_param_1000hz.tx_gps_fix = '1';
	s_send_param_1000hz.data_valid = 1;
	s_send_param_1000hz.checksum = fletcher16_checksum(&(s_send_param_1000hz.msg_length), sizeof(s_send_param_1000hz)-4);

	/*  Filling the 200Hz structure to send the data to the gnc */
	memcpy(&s_send_param_200hz, tx_hdr, 2);
	s_send_param_200hz.msg_length	= sizeof(s_send_param_200hz) - 2;
	s_send_param_200hz.msg_ID		= 0xA2;

	memcpy(&s_send_param_200hz.time, &t, 4);
	memcpy(&s_send_param_200hz.vel_bd_ins, &ins_state_plant_out.V_bd_ins, 12);
	memcpy(&s_send_param_200hz.attitude, &ins_state_plant_out.attitude, 12);

	s_send_param_200hz.checksum = fletcher16_checksum(&(s_send_param_200hz.msg_length), sizeof(s_send_param_200hz)-4);

	/*  Filling the 100Hz structure to send the data to the gnc */
	memcpy(&s_send_param_100hz, tx_hdr, 2);
	s_send_param_100hz.msg_length	= sizeof(s_send_param_100hz) - 2;
	s_send_param_100hz.msg_ID		= 0xA3;

	memcpy(&s_send_param_100hz.time, &t, 4);
	s_send_param_100hz.latitude = ins_state_plant_out.latitude*10000000;
	s_send_param_100hz.longitude = ins_state_plant_out.longitude*10000000;
	s_send_param_100hz.Alt = ins_state_plant_out.Alt;

	memcpy(&s_send_param_100hz.V_ned_ins, &ins_state_plant_out.V_ned_ins, 12);

#ifdef XPLANE_IN_LOOP
	memcpy(&s_send_param_100hz.speed_tas, &xp_states.v_tas, 4);
#else
	memcpy(&s_send_param_100hz.speed_tas, &ins_state_plant_out.V_bd_ins[0], 4);
#endif

#ifdef XPLANE_IN_LOOP
	memcpy(&s_send_param_100hz.speed_gs, &xp_states.v_true_gnd, 4);
#else
	float gs_speed = sqrt(ins_state_plant_out.V_ned_ins[1]*ins_state_plant_out.V_ned_ins[1] + ins_state_plant_out.V_ned_ins[0]*ins_state_plant_out.V_ned_ins[0] );
	memcpy(&s_send_param_100hz.speed_gs, &gs_speed, 4);
#endif

s_send_param_100hz.tx_gps_fix = 4;
s_send_param_100hz.data_valid = 5;

	s_send_param_100hz.checksum = fletcher16_checksum(&(s_send_param_100hz.msg_length), sizeof(s_send_param_100hz)-4);
}


void fill_data_for_tranmission_to_LAT_AP(double_t t,float latitude_point, float longitude_point,float Alt,float V_bd_ins[] ,float V_ned_ins[],float ax_bd_ins[],float Body_rate_bf_ins[],float attitude[])
{
	memcpy(&s_send_param_100hz_lat, tx_hdr, 2);

	s_send_param_100hz_lat.msg_length	= sizeof(s_send_param_100hz_lat);// full message length

	s_send_param_100hz_lat.msg_ID = 10;


	//s_send_param_100hz_lat.set_home = 1;
	s_send_param_100hz_lat.plant_cycles = s_send_param_100hz_lat.plant_cycles + 1;

	s_send_param_100hz_lat.time = (float)t; // time in seconds
	
	
	// s_send_param_100hz_lat.gyro[0] = 0.1f; // gyro x
	// s_send_param_100hz_lat.gyro[1] = 0.3f;
	// s_send_param_100hz_lat.gyro[2] = 0.2f;
	s_send_param_100hz_lat.gyro[0] = Body_rate_bf_ins[0];
	s_send_param_100hz_lat.gyro[1] = Body_rate_bf_ins[1];
	s_send_param_100hz_lat.gyro[2] = Body_rate_bf_ins[2];

	s_send_param_100hz_lat.accel_body[0]=(ax_bd_ins[0] - (vehicle.mg_b[0]/mass));// sending gravity subtracted acceleration to ardu
	s_send_param_100hz_lat.accel_body[1]=(ax_bd_ins[1] - (vehicle.mg_b[1]/mass));
	s_send_param_100hz_lat.accel_body[2]=(ax_bd_ins[2] - (vehicle.mg_b[2]/mass)); 

	s_send_param_100hz_lat.home[0] = (uint32_t)(s_home_state.lat*10000000); // 10^7 deg
	s_send_param_100hz_lat.home[1] = (uint32_t)(s_home_state.longt*10000000);// 10^7 deg
	s_send_param_100hz_lat.home[2] = (uint32_t)(s_home_state.alt_msl*100); // cm

	// evaluate checksum from message length , not including header and cheksum
	s_send_param_100hz_lat.checksum = fletcher16_checksum(&(s_send_param_100hz_lat.msg_length), sizeof(s_send_param_100hz_lat)-4);

}

void Send_data_to_GNC(int fd)
{
	//tx_bytes_temp = SIO_write(PORT0, &s_send_param_100hz_lat, sizeof(s_send_param_100hz_lat));
	tx_bytes_temp = serial_send(fd, &s_send_param_100hz_lat, sizeof(s_send_param_100hz_lat));
}


void rt_scheduler_tick(struct timespec* next, uint32_t hz, int64_t *delay_ns, int64_t *loop_time_dt) 
{
	static struct timespec previous_now;
	static first_time_flag = 1;
	struct timespec now;


	clock_gettime(CLOCK_MONOTONIC, &now);
	//true time elapsed since last call
	*loop_time_dt = (now.tv_sec - previous_now.tv_sec) * 1000000000LL + (now.tv_nsec - previous_now.tv_nsec);
	previous_now.tv_nsec = now.tv_nsec;
	previous_now.tv_sec  = now.tv_sec;
	if (first_time_flag ==1) {
		first_time_flag = 0;
		previous_now = now;
		*loop_time_dt = 0;
	}


	*delay_ns = (now.tv_sec - next->tv_sec) * 1000000000LL + (now.tv_nsec - next->tv_nsec);
	int64_t period_ns = 1000000000LL / hz;

	if (delay_ns > 0) {
		int64_t periods_missed = *delay_ns / period_ns;
		if (periods_missed < 1) periods_missed = 1;

		int64_t increment_ns = periods_missed * period_ns;
		next->tv_nsec = now.tv_nsec + increment_ns;
		next->tv_sec  = now.tv_sec + next->tv_nsec / 1000000000LL;
		next->tv_nsec = next->tv_nsec % 1000000000LL;
	} else {
		next->tv_nsec += period_ns;
		if (next->tv_nsec >= 1000000000) {
			next->tv_nsec -= 1000000000;
			next->tv_sec += 1;
		}
	}

	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL);
}


int receive_data_from_GNC(int fd_serial_gnc,S_SerialPort *serial)
{
	uint8_t temp_buffer[1024]={0};
  
	int data_receive_count = 0;
	data_receive_count = serial_receive(fd_serial_gnc, temp_buffer, sizeof(temp_buffer)); // read data from serial port
	serial->data_recv_byte_counter = serial->data_recv_byte_counter + data_receive_count;

	if ((data_receive_count<=0) || (serial->data_recv_byte_counter < sizeof(S_DATA_LAT_IN)))
	{
		return 0; // no data received
		printf("Received none\n ");
	}
	// Fill the ring buffer from temp_buffer, starting at serial0->head, with wrapping
	for (int i = 0; i < data_receive_count; i++) {
		serial->data_buffer[serial->head] = temp_buffer[i];
		serial->head = (serial->head + 1) % sizeof(serial->data_buffer); 
	}

	return data_receive_count;

}

void process_received_message_gnc(S_SerialPort *serial, int message_length, S_DATA_LAT_IN *parsed_data)
{
	// Search backwards from head for header bytes 0x72, 0x50
	int header_index = serial->head - 1;
	int bytes_searched = 0;
	int buffer_size = sizeof(serial->data_buffer);

	// Keep searching until we find header or search whole buffer
	while (bytes_searched < buffer_size) 
	{
		// Handle ring buffer wrap-around
		if (header_index < 0) 
		{
			header_index = buffer_size - 1;
		}

		// Get current and previous bytes, handling wrap-around
		int prev_index = (header_index + 1 + buffer_size) % buffer_size;
		
		// Check for header bytes
		if (serial->data_buffer[header_index] == 0x72 && serial->data_buffer[prev_index] == 0x50) 
		{
			// Found header at prev_index
			// printf("Found header at index %d\n", prev_index);
			break;
		}

		header_index--;
		bytes_searched++;
	}

	 //printf("Header received\n");

	if ((bytes_searched >= buffer_size))
	{
		// Header not found or full message not found
	    printf("Header not found in buffer\n");
		return;
	}

	if  (bytes_searched < message_length) 
	{
		printf("Message incomplete\n");
		return; // Full message not yet received
	}

	 //printf("full message receievd\n");
	// Calculate checksum from data in ring buffer first
	uint16_t calc_checksum = 0;
	int curr_index = header_index; 
	int checksum_len = sizeof(S_DATA_LAT_IN) - 2; // Exclude checksum
	uint8_t checksum_data[checksum_len];

	// Copy data for checksum calculation, handling ring buffer wrap
	for(int i = 0; i < checksum_len; i++) {
		curr_index %= buffer_size;
		checksum_data[i] = serial->data_buffer[curr_index++];
	}

	calc_checksum = fletcher16_checksum(checksum_data, checksum_len);

	// Get received checksum from buffer
	curr_index = (header_index + checksum_len) % buffer_size;
    uint16_t received_checksum = (serial->data_buffer[(curr_index + 1) % buffer_size] << 8) |
                             serial->data_buffer[curr_index];

	if(calc_checksum != received_checksum) {
		//printf("Checksum mismatch\n");
		// reset_buffer
		serial->head = 0;
		serial->data_recv_byte_counter=0;
		memset(serial->data_buffer, 0, sizeof(serial->data_buffer));
		 printf("Checksum mismatch\n");
		return;
	}

	// Checksum valid, now parse data into struct
	curr_index = header_index;

	// Copy header
	parsed_data->header[0] = serial->data_buffer[curr_index];
	curr_index = (curr_index + 1) % buffer_size;
	parsed_data->header[1] = serial->data_buffer[curr_index];
	curr_index = (curr_index + 1) % buffer_size;

	// Copy msg_id and length
	parsed_data->msg_id = (serial->data_buffer[(curr_index + 1) % buffer_size] << 8) | 
						serial->data_buffer[curr_index];
	curr_index = (curr_index + 2) % buffer_size;

	parsed_data->msg_length = (serial->data_buffer[(curr_index + 1) % buffer_size] << 8) | 
							serial->data_buffer[curr_index];
	curr_index = (curr_index + 2) % buffer_size;

	parsed_data->ardu_home_set_done = serial->data_buffer[curr_index];
	curr_index = (curr_index + 1) % buffer_size;
	// roll, pitch, yaw
	memcpy(&parsed_data->roll, &serial->data_buffer[curr_index], sizeof(float));
	curr_index = (curr_index + sizeof(float)) % buffer_size;
	memcpy(&parsed_data->pitch, &serial->data_buffer[curr_index], sizeof(float));
	curr_index = (curr_index + sizeof(float)) % buffer_size;
	memcpy(&parsed_data->yaw, &serial->data_buffer[curr_index], sizeof(float));
	curr_index = (curr_index + sizeof(float)) % buffer_size;
	// vn, ve, vd
	//memcpy(&parsed_data->vn, &serial->data_buffer[curr_index], sizeof(float));
	//curr_index = (curr_index + sizeof(float)) % buffer_size;
	//memcpy(&parsed_data->ve, &serial->data_buffer[curr_index], sizeof(float));
	//curr_index = (curr_index + sizeof(float)) % buffer_size;
	//memcpy(&parsed_data->vd, &serial->data_buffer[curr_index], sizeof(float));
	//curr_index = (curr_index + sizeof(float)) % buffer_size;
	// airspeed
	//memcpy(&parsed_data->airspeed, &serial->data_buffer[curr_index], sizeof(float));
	//curr_index = (curr_index + sizeof(float)) % buffer_size;
	// wind[3]
	// for(int i=0;i<3;i++) {
	// 	memcpy(&parsed_data->wind[i], &serial->data_buffer[curr_index], sizeof(float));
	// 	curr_index = (curr_index + sizeof(float)) % buffer_size;
	// }
	// gyro[3]
	// for(int i=0;i<3;i++) {
	// 	memcpy(&parsed_data->gyro[i], &serial->data_buffer[curr_index], sizeof(float));
	// 	curr_index = (curr_index + sizeof(float)) % buffer_size;
	// }

	memcpy(&parsed_data->lat, &serial->data_buffer[curr_index], sizeof(int));
	curr_index = (curr_index + sizeof(int)) % buffer_size;

	memcpy(&parsed_data->lon, &serial->data_buffer[curr_index], sizeof(int));
	curr_index = (curr_index + sizeof(int)) % buffer_size;

	memcpy(&parsed_data->alt, &serial->data_buffer[curr_index], sizeof(int));
	curr_index = (curr_index + sizeof(int)) % buffer_size;

	// motor_cmd[14]
	// First 8 [0 - 7] motors should have the PWM we got from autopilot in this line
	// for(int i=0;i<14;i++) {
	// 	parsed_data->motor_cmd[i] = (serial->data_buffer[(curr_index + 1) % buffer_size] << 8) | serial->data_buffer[curr_index];
	// 	curr_index = (curr_index + 2) % buffer_size;
	// }

	// // actuator_cmd[14] 
	// // First 5 (Aileron, Elevator, Rudder, Flaps, Landing Gear) should have the PWM we got from autopilot in this line
	// for(int i=0;i<14;i++) {
	// 	parsed_data->actuator_cmd[i] = (serial->data_buffer[(curr_index + 1) % buffer_size] << 8) | serial->data_buffer[curr_index];
	// 	curr_index = (curr_index + 2) % buffer_size;
	// }

	// relative position in NED frame of Ardupilot 
	// X, Y, Z
	for(int i=0;i<3;i++) {
		memcpy(&parsed_data->pos_ned[i], &serial->data_buffer[curr_index], sizeof(float));
		curr_index = (curr_index + sizeof(float)) % buffer_size;
	}


	// The structure all this is stored in is called "s_gnc_parsed_data"

	parsed_data->checksum = received_checksum;

	serial->head = 0;
	serial->data_recv_byte_counter=0;
	memset(serial->data_buffer, 0, sizeof(serial->data_buffer));

	//printf("Motor[3] =  %d\n", parsed_data->motor_cmd[0]);
}

void v_update_states_via_ardu()
{
	float u,v,w,phi,theta,psi,p,q,r;
	float wx,wy,wz;
	float vn,ve,vd;

	vehicle.phi = s_gnc_parsed_data.roll;
	vehicle.theta = s_gnc_parsed_data.pitch;
	vehicle.psi = s_gnc_parsed_data.yaw;

	Rotation_matrices_update( vehicle.phi,  vehicle.theta,  vehicle.psi,  vehicle.alpha,  vehicle.beta);

	float v_ned[3]={0};
	float v_bd[3]={0};

	//v_ned[0] = s_gnc_parsed_data.vn;
	//v_ned[1] = s_gnc_parsed_data.ve;
	//v_ned[2] = s_gnc_parsed_data.vd;

	NED_to_body(v_ned,v_bd);

	ideal_plane_state[0]  = v_bd[0];
	ideal_plane_state[1]  = v_bd[1];
	ideal_plane_state[2]  = v_bd[2];

	//ideal_plane_state[3]  = s_gnc_parsed_data.gyro[0];
	//ideal_plane_state[4]  = s_gnc_parsed_data.gyro[1];
	//ideal_plane_state[5]  = s_gnc_parsed_data.gyro[2];

	ideal_plane_state[6]  = s_gnc_parsed_data.roll;
	ideal_plane_state[7]  = s_gnc_parsed_data.pitch;
	ideal_plane_state[8]  = s_gnc_parsed_data.yaw;

	v_update_vehicle_states(ideal_plane_state);

}

void v_update_aero_model(double thr,double ail , double ele,double rud,double beta ,double aoa,int flight_phase)
{
    double c[6];
	int k;
	double gap;

	// ele =-20.0;
	// thr = 0;
	// ail=0;
	// rud=0;
	// beta=0;
	// aoa=0;
	flight_phase =1;

    if (1) 
	{
		//for (int i =0;i<40;i++)
		{
		aero_interpolate(thr, ail, ele, rud, beta, aoa, c,flight_phase);
        //printf("CL=%.9f CD=%.9f CS=%.9f CMl=%.9f CMm=%.9f CMn=%.9f Elevator=%.9f\n",c[0], c[1], c[2], c[3], c[4], c[5],ele);
	//	ele = ele +1;	
		}
    } 
	else 
	{	
        aero_interpolate_ex(thr, ail, ele, rud, beta, aoa, c, &k, &gap,flight_phase);
        printf("CL=%.9f CD=%.9f CS=%.9f CMl=%.9f CMm=%.9f CMn=%.9f | k=%d gap=%.6g\n",
               c[0], c[1], c[2], c[3], c[4], c[5], k, gap);
	}

	vehicle.CL_direct = c[0];
	vehicle.CD_direct = c[1];
	vehicle.CY_direct = c[2];
	vehicle.Cl_direct = c[3];
	vehicle.Cm_direct = c[4];
	vehicle.Cn_direct = c[5];

}






