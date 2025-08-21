
#include <stdio.h>
#include <sched.h>
//#include <sys/resource.h>
#include <sys/syscall.h>
#include <rt.h>
#include <errno.h>

static int sched_setattr(pid_t pid,
              const struct sched_attr *attr,
              unsigned int flags)
{
    return syscall(__NR_sched_setattr, pid, attr, flags);
}

static int sched_getattr (pid_t pid, struct sched_attr *attr,unsigned int size, unsigned int flags)
{
    return syscall (__NR_sched_getattr, pid, attr, size, flags);
}

