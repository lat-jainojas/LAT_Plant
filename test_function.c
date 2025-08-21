
#include <math.h>
#include "math_util.h"
#include "plant.h"

void test_ins_state_update_every_hundred_cycle(float ideal_plane_state[],float ins_states[])
{
	
	float phi = 0.0f, theta = 0.0f, psi = 0.0f;
	float R_v_v1[3][3], R_v1_v2[3][3], R_v2_b[3][3], R_v_b[3][3];
	float temp3X3_1[3][3], temp3X1_1[3][1], temp3X1_2[3][1];

	array_initd((float*)temp3X3_1, 9);
	array_initd((float*)temp3X1_1, 3);
	array_initd((float*)temp3X1_2, 3);

	array_initd((float*)R_v_v1, 9);
	array_initd((float*)R_v1_v2, 9);
	array_initd((float*)R_v2_b, 9);
	array_initd((float*)R_v_b, 9);

	phi   = ideal_plane_state[6];
	theta = ideal_plane_state[7];
	psi   = ideal_plane_state[8];

	R_v_v1[0][0]= cosf(psi);
	R_v_v1[0][1]= sinf(psi);
	R_v_v1[0][2]= 0.0;
	R_v_v1[1][0]= -sinf(psi);
	R_v_v1[1][1]= cosf(psi);
	R_v_v1[1][2]= 0.0;
	R_v_v1[2][0]= 0.0;
	R_v_v1[2][1]= 0.0;
	R_v_v1[2][2]= 1.0;
	 
	R_v1_v2[0][0]= cosf(theta);
	R_v1_v2[0][1]= 0.0;
	R_v1_v2[0][2]= -sinf(theta);
	R_v1_v2[1][0]= 0.0;
	R_v1_v2[1][1]= 1.0;
	R_v1_v2[1][2]= 0.0;
	R_v1_v2[2][0]= sinf(theta);
	R_v1_v2[2][1]= 0.0;
	R_v1_v2[2][2]= cosf(theta);
	
	
//	R_v1_v2={{cosf(theta),0.0,-(sinf(theta))},{0.0,1.0,0.0},{sinf(theta),0.0,cosf(theta)}};
//	R_v2_b={{1.0,0.0,0.0},{0.0,cosf(phi),sinf(phi)},{0.0,-(sinf(phi)),cosf(phi)}};
	
	R_v2_b[0][0]= 1.0;
	R_v2_b[0][1]= 0.0;
	R_v2_b[0][2]= 0.0;
	R_v2_b[1][0]= 0.0;
	R_v2_b[1][1]= cosf(phi);
	R_v2_b[1][2]= sinf(phi);
	R_v2_b[2][0]= 0.0;
	R_v2_b[2][1]= -sinf(phi);
	R_v2_b[2][2]= cosf(phi);

	//R_v_b=R_v2_b*R_v1_v2*R_v_v1; Matrix multiplication


	MatrixMultiply_old(R_v1_v2, 3, 3, R_v_v1, 3, 3, temp3X3_1);
	MatrixMultiply_old(R_v2_b, 3, 3, temp3X3_1, 3, 3, R_v_b);

	transposedmxnAToB(3, 3, R_v_b, temp3X3_1);
	
	temp3X1_1[0][0] = ideal_plane_state[0];
	temp3X1_1[1][0] = ideal_plane_state[1];
	temp3X1_1[2][0] = ideal_plane_state[2];

	MatrixMultiply_old(temp3X3_1, 3, 3, temp3X1_1, 3, 1, temp3X1_2);

	ins_states[0] = temp3X1_2[0][0];  //VX
	ins_states[1] = temp3X1_2[1][0]; // VY
	ins_states[2] = temp3X1_2[2][0];// VZ

	ins_states[3] = ideal_plane_state[6];  //phi
	ins_states[4] = ideal_plane_state[7]; //theta
	ins_states[5] = ideal_plane_state[8];//psi

	ins_states[6] = ideal_plane_state[9];   //  X
	ins_states[7] = ideal_plane_state[10]; // Y
	ins_states[8] = ideal_plane_state[11];// Z

	//MatrixMultiply_old(temp3X3_1,3,3,temp3X1_1,3,1,temp3X1_2);
}
