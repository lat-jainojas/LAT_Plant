#include <time.h>

#define NSEC_PER_SEC 1000000000
#define NSEC_PER_MSEC 1000000
#define MAX_SAFE_STACK (8 *1024)
#define PLANT_PRIORITY 99
#define OBC_PRIORITY 99
//#define MY_SCHED_POLICY SCHED_FIFO
//#define MY_SCHED_POLICY SCHED_RR
#define MY_SCHED_POLICY SCHED_DEADLINE


struct timespec finddifftime(struct timespec start, struct timespec end);
void stack_prefault(void);
float timeElapsed1(void);
float timeElapsed2(void);
float timeElapsed3(void);
float timeElapsed4(void);