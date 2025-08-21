#include <math.h>
#include "math_util.h"
/*float t_step_imu=0.01;
void imu_sensor(float Body_rate[])
{
	static float p_o_dot,q_o_dot,r_o_dot,p_o,q_o,r_o;
	float zeta_p=.7;
	float zeta_q=.7;
	float zeta_r=.7;
	int i=0;
	int w_p=100;
	int w_q=100;
	int w_r=100;
	float p_o_dot_dot=0.0,q_o_dot_dot=0.0,r_o_dot_dot=0.0;
	
	p_o_dot_dot = Body_rate[0]*w_p*w_p - 2*zeta_p*w_p*p_o_dot - p_o*w_p*w_p;  
	q_o_dot_dot = Body_rate[1]*w_q*w_q - 2*zeta_q*w_q*q_o_dot - q_o*w_q*w_q;  
	r_o_dot_dot = Body_rate[2]*w_r*w_r - 2*zeta_r*w_r*r_o_dot - r_o*w_r*w_r;  
	
	for(i=0;i<4;i++)
	{
		p_o_dot = p_o_dot_dot*(t_step_imu/4) + p_o_dot;
		q_o_dot = q_o_dot_dot*(t_step_imu/4)+ q_o_dot;
		r_o_dot = r_o_dot_dot*(t_step_imu/4) + r_o_dot;
	}
	for(i=0;i<4;i++)
	{
		p_o = p_o_dot*(t_step_imu/4) + p_o;
		q_o = q_o_dot*(t_step_imu/4) + q_o;
		r_o = r_o_dot*(t_step_imu/4)+ r_o;
	}
	Body_rate[0]=p_o;
	Body_rate[1]=q_o;
	Body_rate[2]=r_o;
	
}*/