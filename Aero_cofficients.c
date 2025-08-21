#include <math.h>
#include <math_util.h>

#include "aero.h"
//#include "ap.h"

float Cdo,Cd_alpha,Cd_delta_e,Cd_brake;
float Clo,Cl_delta_a,Cl_delta_r,Cl_delta_e,Cl_alpha,Cl_beta,Cl_p,Cl_r;
float Cno,Cn_delta_a,Cn_delta_r,Cn_delta_e,Cn_alpha,Cn_beta,Cn_r,Cn_p;
float CYo,CY_beta,CY_delta_r,CY_r;
float Cmo,Cm_alpha,Cm_delta_e,Cm_delta_a,Cm_delta_r,Cm_beta,Cm_q;
float CLo,CL_alpha,CL_delta_e,CL_delta_a,CL_delta_r,CL_beta,CL_q;


/* CLo and Clo both variables are present.... */

void Aero_cofficients(float t)
{

	CLo = 0.262f*0; CL_alpha = 5.33f*0; CL_delta_e = 0.38f*0; CL_delta_a = 0; CL_delta_r = 0; CL_beta = 0; CL_q = 6.027f*0;

	Cdo=0.0446f*0; Cd_alpha=0.369f*0; Cd_delta_e=0.028f*0; Cd_brake=0.5f*0;

	Cmo=0.064f*0; Cm_delta_e=-1.343f*0; Cm_alpha=-1.2f*0; Cm_delta_a=0; Cm_delta_r=0; Cm_beta=0; Cm_q=-16.84f*0;

	CYo=0.0f*0; CY_beta=-0.23f*0; CY_delta_r=0.1539f*0; CY_r=0.128f*0;

	Clo=0.0f*0; Cl_delta_a=0.283f*0; Cl_delta_r=0.005f*0;  Cl_delta_e=0; Cl_alpha=0; Cl_beta=-0.057f*0;Cl_p=-0.567f*0;Cl_r=0.203f*0;

	Cno=0.0f*0; Cn_delta_a=-0.052f*0 ;Cn_delta_r=-0.044f*0;  Cn_delta_e=0; Cn_alpha=0; Cn_beta=0.047f*0; Cn_r=-0.054f*0;Cn_p=-0.084f*0;

}

void Aero_perturbed_coff(float t)
{
	/*float cmalpha=1;
	float cmdelta_e=1;
	float cldelta_r=1;
	float cldelta_a=1;
	float cndelta_a=1;
	float cndelta_r=1;
	float cdalpha=1;
	float cLalpha=1;
	float cLdelta_e=1;
	float cddelta_e=1;
	float cybeta=1;
	float cnbeta=1;
	float clbeta=1;
	float clp=1;
	float clr=1;
	float cnr=1;
	float cnp=1;
	float cmq=1;
	float cLq=1;
	float cyr=1;
	float cydelta_r=1;


	if(t<tf1)                  //||(t>tf4))
	{
		CLo =0.354*0; CL_alpha=4.972*0; CL_delta_e=0.265*0; CL_delta_a=0; CL_delta_r=0; CL_beta=0; CL_q=37.259*0;
	}
	else
	{
	CLo =0.354; CL_alpha=4.972; CL_delta_e=0.265; CL_delta_a=0; CL_delta_r=0; CL_beta=0; CL_q=37.259;
	}

	Cdo=0.036; Cd_alpha=0.061*cdalpha; Cd_delta_e=0.026*cddelta_e; Cd_brake= 0.12;

	Cmo=0.052; Cm_delta_e= ((-1.008)*cmdelta_e); Cm_alpha=-0.496*cmalpha; Cm_delta_a=0; Cm_delta_r=0; Cm_beta=0; Cm_q= ((-11.79)*cmq);

	CYo= (-0.013); CY_beta=-0.531*cybeta; CY_delta_r=0.005*cydelta_r;CY_r= 0.469*cyr;

	Clo=0.002; Cl_delta_a=-0.135*cldelta_a; Cl_delta_r=0.150*cldelta_r;  Cl_delta_e=0; Cl_alpha=0; Cl_beta=((-0.031)*clbeta);Cl_p= ((-0.731)*clp);Cl_r= 0.125*clr;

	Cno=0.001; Cn_delta_a= ((-0.0095)*cndelta_a) ;Cn_delta_r= ((-0.05)*cndelta_r);  Cn_delta_e=0; Cn_alpha=0; Cn_beta=0.061*cnbeta; Cn_r= ((-0.063)*cnr); Cn_p=  ((-0.065)*cnp);
	 */
}
void alpha_exceed_coff(void)
{

	//Cm_alpha= 0;
	//CL_alpha= 0;
	//%Cd_alpha= 2*Cd_alpha;
}
