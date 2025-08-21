
/*
	x86 logger code once serial commn is done  at shm
*/

#include <stdio.h>
#include <string.h>
#include <unistd.h> 
#include <time.h>
#include <sched.h>
#include <sys/shm.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <sys/stat.h>        /* For mode constants */
#include <fcntl.h>           /* For O_* constants */

//#include <sys/stat.h>
#include <sys/ipc.h>
//#include <sys/sem.h>
//#include <sys/wait.h>
#pragma pack(1)
#include "srl_log_common.h"

#define OBC_IN_LOOP

void log_data();

uint16_t fletcher16_checksum(const uint8_t *data, size_t len) {
	uint32_t c0 = 0, c1 = 0;
	unsigned int i;
	for (i = 0; i < len; ++i) {
		c0 = c0 + *data++;
		c1 = c1 + c0;
	}
	c0 = c0 % 255;
	c1 = c1 % 255;
	return (c1 << 8 | c0);
}

int main()
{
	int i = 0, ret = 0;
	FILE *fp1 = fopen("oil_out.dat","w");
	oil_log_sturct *oil_log_ptr = 0;
	//union semun sem,sem_temp;
	//struct sembuf sop;
	int shm_id=0;
	key_t shm_key;
	unsigned char *shm_addr,*addr;
	
	int sem_id=0;
	key_t sem_key;
	
	//struct sched_param param;
	//FILE* fp1;
	//fp1 = fopen("telemetry.dat","w");
	
	printf("logging file \n");

	shm_key = ftok("./",'d');
	if(shm_key < 0)
	{
		perror("shm key error");
		return 0;
	}
	shm_id = shmget(shm_key,MAX_BUFF, 0666);
	if(shm_id < 0)
	{
		perror("shm id error");
		return 0;
	}
	shm_addr = shmat(shm_id,NULL,0);
	if(shm_addr < 0)
	{
		perror("shm addr error");
		return 0;
	}

	/*
	// Semaphore creation etc 
	sem_key = ftok("./", 'A');
	sem_id = semget(sem_key, 1, 0600);
	if (sem_id == -1) {
		perror("sempahore not created");
		exit(0);
	}
	// semaphore initialize 
	sem.val = 1;
	ret = semctl(sem_id, 0, SETVAL, sem);
	if (ret == -1) {
		perror("semctl failed in loader");
		exit(-1);
	}
	ret = semctl(sem_id, 0, GETVAL);
	//ret = semctl(sem_id, sem_temp, GETVAL);
	if (ret < 0) {
		perror("semctl failed with GETVAL");
	}
         */
	

	//sched_getparam(getpid(),&param);
	//param.sched_priority = 1;
	//sched_setscheduler(getpid(),SCHED_FIFO,&param);

	addr = shm_addr;

	while(addr < (shm_addr + MAX_BUFF))
	{

		oil_log_ptr = (oil_log_sturct*)(addr);

		fprintf(fp1,"%31.15lf ", (*oil_log_ptr).time);
		fprintf(fp1,"%31.15lf ", (*oil_log_ptr).t);
		fprintf(fp1," %u  ", (*oil_log_ptr).ins_arrival_time);
		fprintf(fp1,"%31.15lf ", (*oil_log_ptr).plant_exec_time);
		fprintf(fp1," %u  ", (*oil_log_ptr).ins_data_miss);

		for(int i = 0; i < 12; i++)
		{
			fprintf(fp1,"%31.15lf ",(*oil_log_ptr).ideal_plant_state[i]);
		}
		for(int i = 0; i < 12; i++)
		{
			fprintf(fp1,"%31.15lf ",(*oil_log_ptr).gnc_state_dem[i]);
		}
		for(int i = 0; i < 12; i++)
		{
			fprintf(fp1,"%i ",(*oil_log_ptr).pwm_out[i]);
		}
		for(int i = 0; i < 12; i++)
		{
			fprintf(fp1,"%31.15lf  ",(*oil_log_ptr).actr_out[i]);
		}
		for(int i = 0; i < 4; i++)
		{
			fprintf(fp1,"%i  ",(*oil_log_ptr).rpm_out[i]);
		}

		fprintf(fp1,"\n");
		addr += sizeof(oil_log_sturct);
	}
	ret = shmdt(shm_addr);
	if(ret < 0)
	{
		perror("Error detaching shm");
	}
	else
		printf("detached shm\n");
	ret = shmctl(shm_id,IPC_RMID,NULL);
	if(ret < 0)
	{
		perror("Error unlinking shm");
	}
	printf("unlinked shm\n");
	/*
	ret = shm_unlink(shm_addr);
	if(ret < 0)
	{
		perror("Error unlinking shm");
	}
	printf("unlinked shm\n");
	if(shmctl(shm_id,IPC_RMID,NULL) < 0){perror("Error in shmctl ");}
	*/
	fclose(fp1);
	printf("Now logging additional data \n");
	log_data();
}


void log_data()
{
	unsigned int i=0;
	int ret=0;
	FILE *fp_stdlog = fopen("telemetry.dat","w");
	log_struct *log_ptr=0;

	//union semun sem,sem_temp;
	//struct sembuf sop;
	int shm_id=0;
	key_t shm_key;
	unsigned char *shm_addr,*addr;
	
	int sem_id=0;
	key_t sem_key;
	
	//struct sched_param param;
	//FILE* fp1;
	//fp1 = fopen("telemetry.dat","w");
	
	printf("logging file \n");

	shm_key = ftok("./",'c');
	if(shm_key < 0)
	{
		perror("shm key error");
		return ;
	}
	shm_id = shmget(shm_key,MAX_BUFF2, 0666);
	if(shm_id < 0)
	{
		perror("shm id error");
		return ;
	}
	shm_addr=0;
	shm_addr = shmat(shm_id,NULL,0);
	if(shm_addr < 0)
	{
		perror("shm addr error");
		return ;
	}
	addr=(unsigned char*)shm_addr;
	
	while(addr < shm_addr + MAX_BUFF2)
	{
		i=0;
		while((addr[i] != 0x70) && (addr[i+1] != 0x52))
		{
			i++;
			//printf("headers not found\n");
		}
		addr  += i;
		log_ptr = (log_struct*)(addr);

		if((*log_ptr).checksum == fletcher16_checksum(((unsigned char*)log_ptr)+2, sizeof(*log_ptr)-4))
		{
		/*
			printf("  \033[0;32m[VALID]\n");
			//fprintf(fp_stdlog," VALID 1\n");
			fprintf(fp_stdlog,"  1\n");
			fprintf(fp_stdlog,"\n");
		*/
		}	
		else
		{
			addr += sizeof(log_struct);
			continue;
		/*
			printf("  \033[0;31m[INVALID]\n");
			//fprintf(fp_stdlog," INVALID 00000 \n");
			fprintf(fp_stdlog," 00000\n");
			fprintf(fp_stdlog,"\n");
		*/
		}	

		fprintf(fp_stdlog,"%d %d %ld ",(*log_ptr).health, (*log_ptr).status, (*log_ptr).t_rtc);
#ifndef OBC_IN_LOOP
		//fprintf(fp_stdlog,"%u ",(*log_ptr).ins_log.t_gps);
		fprintf(fp_stdlog,"%f ",(*((float*)(&((*log_ptr).ins_log.t_gps)))));
#endif
#ifdef OBC_IN_LOOP
		//fprintf(fp_stdlog,"%u ",(*log_ptr).ins_log.t_gps);
		fprintf(fp_stdlog,"%f ",(*((float*)(&((*log_ptr).ins_log.t_gps)))));
#endif
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ins_log.pos_sensed[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ins_log.vel_sensed[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ins_log.acc_sensed[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ins_log.euler_angles_sensed[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ins_log.bdrate_sensed[i]);

		//fprintf(fp_stdlog,"%d ",(*log_ptr).ins_log.count_ins1);
		//fprintf(fp_stdlog,"%d ",(*log_ptr).ins_log.count_ins2);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.pos_dem[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.vel_dem[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.acc_dem[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.euler_angles_dem[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.bdrate_dem[i]);
		for(i=0;i<3;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.bdrate_dot_dem[i]);			
		for(i=0;i<4;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.thrust[i]);				
		for(i=0;i<4;i++)
			fprintf(fp_stdlog,"%f ",(*log_ptr).ap_log.thrust_gen[i]);				


		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_phi.flg_intgr  ,(*log_ptr).flg_phi.flg_drvt  ,(*log_ptr).flg_phi.flg_sqrt1  ,(*log_ptr).flg_phi.flg_sqrt2  ,(*log_ptr).flg_phi.flg_sqrt3  ,(*log_ptr).flg_phi.flg_sol_lim  ,(*log_ptr).flg_phi.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_theta.flg_intgr,(*log_ptr).flg_theta.flg_drvt,(*log_ptr).flg_theta.flg_sqrt1,(*log_ptr).flg_theta.flg_sqrt2,(*log_ptr).flg_theta.flg_sqrt3,(*log_ptr).flg_theta.flg_sol_lim,(*log_ptr).flg_theta.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_psi.flg_intgr  ,(*log_ptr).flg_psi.flg_drvt  ,(*log_ptr).flg_psi.flg_sqrt1  ,(*log_ptr).flg_psi.flg_sqrt2  ,(*log_ptr).flg_psi.flg_sqrt3  ,(*log_ptr).flg_psi.flg_sol_lim  ,(*log_ptr).flg_psi.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_p.flg_intgr    ,(*log_ptr).flg_p.flg_drvt    ,(*log_ptr).flg_p.flg_sqrt1    ,(*log_ptr).flg_p.flg_sqrt2    ,(*log_ptr).flg_p.flg_sqrt3    ,(*log_ptr).flg_p.flg_sol_lim    ,(*log_ptr).flg_p.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_q.flg_intgr    ,(*log_ptr).flg_q.flg_drvt    ,(*log_ptr).flg_q.flg_sqrt1    ,(*log_ptr).flg_q.flg_sqrt2    ,(*log_ptr).flg_q.flg_sqrt3    ,(*log_ptr).flg_q.flg_sol_lim    ,(*log_ptr).flg_q.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_r.flg_intgr    ,(*log_ptr).flg_r.flg_drvt    ,(*log_ptr).flg_r.flg_sqrt1    ,(*log_ptr).flg_r.flg_sqrt2    ,(*log_ptr).flg_r.flg_sqrt3    ,(*log_ptr).flg_r.flg_sol_lim    ,(*log_ptr).flg_r.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_u.flg_intgr    ,(*log_ptr).flg_u.flg_drvt    ,(*log_ptr).flg_u.flg_sqrt1    ,(*log_ptr).flg_u.flg_sqrt2    ,(*log_ptr).flg_u.flg_sqrt3    ,(*log_ptr).flg_u.flg_sol_lim    ,(*log_ptr).flg_u.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_v.flg_intgr    ,(*log_ptr).flg_v.flg_drvt    ,(*log_ptr).flg_v.flg_sqrt1    ,(*log_ptr).flg_v.flg_sqrt2    ,(*log_ptr).flg_v.flg_sqrt3    ,(*log_ptr).flg_v.flg_sol_lim    ,(*log_ptr).flg_v.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_w.flg_intgr    ,(*log_ptr).flg_w.flg_drvt    ,(*log_ptr).flg_w.flg_sqrt1    ,(*log_ptr).flg_w.flg_sqrt2    ,(*log_ptr).flg_w.flg_sqrt3    ,(*log_ptr).flg_w.flg_sol_lim    ,(*log_ptr).flg_w.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_x.flg_intgr    ,(*log_ptr).flg_x.flg_drvt    ,(*log_ptr).flg_x.flg_sqrt1    ,(*log_ptr).flg_x.flg_sqrt2    ,(*log_ptr).flg_x.flg_sqrt3    ,(*log_ptr).flg_x.flg_sol_lim    ,(*log_ptr).flg_x.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_y.flg_intgr    ,(*log_ptr).flg_y.flg_drvt    ,(*log_ptr).flg_y.flg_sqrt1    ,(*log_ptr).flg_y.flg_sqrt2    ,(*log_ptr).flg_y.flg_sqrt3    ,(*log_ptr).flg_y.flg_sol_lim    ,(*log_ptr).flg_y.flg_intwindup);
		fprintf(fp_stdlog,"%d %d %d %d %d %d %d   ",(*log_ptr).flg_z.flg_intgr    ,(*log_ptr).flg_z.flg_drvt    ,(*log_ptr).flg_z.flg_sqrt1    ,(*log_ptr).flg_z.flg_sqrt2    ,(*log_ptr).flg_z.flg_sqrt3    ,(*log_ptr).flg_z.flg_sol_lim    ,(*log_ptr).flg_z.flg_intwindup);

		//if ((*log_ptr).checksum == fletcher16_checksum(((unsigned char*)log_ptr)+2, 162))
/*
		if((*log_ptr).checksum == fletcher16_checksum(((unsigned char*)log_ptr)+2, sizeof(*log_ptr)-4))			
		{
			printf("  \033[0;32m[VALID]\n");
			//fprintf(fp_stdlog," VALID 1\n");
			fprintf(fp_stdlog,"  1\n");
			fprintf(fp_stdlog,"\n");	
		}	
		else
		{ 
			printf("  \033[0;31m[INVALID]\n");
			//fprintf(fp_stdlog," INVALID 00000 \n");
			fprintf(fp_stdlog," 00000\n");
			fprintf(fp_stdlog,"\n");
		}	
*/
		fprintf(fp_stdlog,"\n");
		addr += sizeof(log_struct);
	}	
	ret = shmdt(shm_addr);
	if(ret < 0)
	{
		perror("Error detaching shm2");
	}
	printf("detached shm2\n");
}
