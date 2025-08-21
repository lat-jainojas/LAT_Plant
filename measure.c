#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <math.h>
#include <time.h>
/*
#include <sched.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/shm.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ipc.h>
#include <sys/sem.h>
#include <sys/wait.h>
*/
#include <errno.h>
#include <math.h>


#include "measure.h"


void stack_prefault(void)
{
        unsigned char dummy[MAX_SAFE_STACK];
        memset(dummy, 0, MAX_SAFE_STACK);
        return;
}

void handle_error(int retval)
{
        if(retval != 0)
        {
                printf("Error! Exiting with status:(%d) \n",retval);
                exit(retval);
        }
}


struct timespec finddifftime(struct timespec start, struct timespec end)
{
        struct timespec temp;
        if ((end.tv_nsec-start.tv_nsec)<0)
        {
                temp.tv_sec = end.tv_sec-start.tv_sec-1;
                temp.tv_nsec = 1000000000+end.tv_nsec-start.tv_nsec;
        }
        else
        {
                temp.tv_sec = end.tv_sec-start.tv_sec;
                temp.tv_nsec = end.tv_nsec-start.tv_nsec;
        }

        while(temp.tv_nsec >= NSEC_PER_SEC)
        {
                temp.tv_nsec -= NSEC_PER_SEC;
                temp.tv_sec++;
        }
        return temp;
}



float timeElapsed1()
{
         static struct timespec prevTime;
         static int initialized = 0;
         struct timespec currentTime;
         struct timespec diffTime;
         int diffnsec;
         if(!initialized)
         {
                 clock_gettime(CLOCK_MONOTONIC ,&prevTime);
                 initialized=1;
                 return 0.0;
         }
         else
         {
                 clock_gettime(CLOCK_MONOTONIC ,&currentTime);
                 diffTime  =  finddifftime(prevTime, currentTime);
                 prevTime.tv_sec  = currentTime.tv_sec;
                 prevTime.tv_nsec = currentTime.tv_nsec;
                 return ((float)(diffTime.tv_nsec+(diffTime.tv_sec*NSEC_PER_SEC))/1000.0);
         }
}

float timeElapsed2()
{
         static struct timespec prevTime;
         static int initialized = 0;
         struct timespec currentTime;
         struct timespec diffTime;
         int diffnsec;
         if(!initialized)
         {
                 clock_gettime(CLOCK_MONOTONIC ,&prevTime);
                 initialized=1;
                 return 0.0;
         }
         else
         {
                 clock_gettime(CLOCK_MONOTONIC ,&currentTime);
                 diffTime  =  finddifftime(prevTime, currentTime);
                 prevTime.tv_sec  = currentTime.tv_sec;
                 prevTime.tv_nsec = currentTime.tv_nsec;
                 return ((float)(diffTime.tv_nsec+(diffTime.tv_sec*NSEC_PER_SEC))/1000.0);
         }
}
float timeElapsed3()
{
         static struct timespec prevTime;
         static int initialized = 0;
         struct timespec currentTime;
         struct timespec diffTime;
         int diffnsec;
         if(!initialized)
         {
                 clock_gettime(CLOCK_MONOTONIC ,&prevTime);
                 initialized=1;
                 return 0.0;
         }
         else
         {
                 clock_gettime(CLOCK_MONOTONIC ,&currentTime);
                 diffTime  =  finddifftime(prevTime, currentTime);
                 prevTime.tv_sec  = currentTime.tv_sec;
                 prevTime.tv_nsec = currentTime.tv_nsec;
                 return ((float)(diffTime.tv_nsec)/1000);
         }
}

float timeElapsed4()
{
         static struct timespec prevTime;
         static int initialized = 0;
         struct timespec currentTime;
         struct timespec diffTime;
         int diffnsec;
         if(!initialized)
         {
                 clock_gettime(CLOCK_MONOTONIC ,&prevTime);
                 initialized=1;
                 return 0.0;
         }
         else
         {
                 clock_gettime(CLOCK_MONOTONIC ,&currentTime);
                 diffTime  =  finddifftime(prevTime, currentTime);
                 prevTime.tv_sec  = currentTime.tv_sec;
                 prevTime.tv_nsec = currentTime.tv_nsec;
                 return ((float)(diffTime.tv_nsec)/1000);
         }
}
