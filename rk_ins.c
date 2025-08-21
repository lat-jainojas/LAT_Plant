#include <math.h>
#include "math_util.h"
#include "plant.h"
#define NUM_STATEVARS_INS 9
/*
void rk4_ins(float y[],float t,float h)
{
	float hh=0.0,h6=0.0,th=0.0;
	int i=0;
	float dydt[NUM_STATEVARS_INS],dyt[NUM_STATEVARS_INS],dym[NUM_STATEVARS_INS]; // differential value of y wrt t
	float yt[NUM_STATEVARS_INS];

	array_initd(yt,NUM_STATEVARS_INS);
	array_initd(dydt,NUM_STATEVARS_INS);
	array_initd(dyt,NUM_STATEVARS_INS);
	array_initd(dym,NUM_STATEVARS_INS);
	
	hh=0.5*h;
	h6=h/6.0;
	
	ins_derivative(y,t,dydt);	
	for(i=0;i<NUM_STATEVARS_INS;i++)
	{
		yt[i] = y[i]+ (hh*dydt[i]);
	}

	th = t+hh;
	ins_derivative(yt,th,dyt);
	for(i=0;i<NUM_STATEVARS_INS;i++)
	{
		yt[i] = y[i] + (hh*dyt[i]);
	}

	ins_derivative(yt,th,dym);
	for(i=0;i<NUM_STATEVARS_INS;i++)
	{
		yt[i] = y[i]+h*dym[i];
	}
	for(i=0;i<NUM_STATEVARS_INS;i++)
	{
		dym[i] = dym[i] + dyt[i];
	}
	ins_derivative(yt,t+h,dyt);
	for(i=0;i<NUM_STATEVARS_INS;i++)
	{
		y[i]=y[i]+h6*(dydt[i] +dyt[i] + (2.0*dym[i]));
	}

}
*/