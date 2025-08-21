extern float Cdo,Cd_alpha,Cd_delta_e,Cd_brake;
extern float Clo,Cl_delta_a,Cl_delta_r,Cl_delta_e,Cl_alpha,Cl_beta,Cl_p,Cl_r;
extern float Cno,Cn_delta_a,Cn_delta_r,Cn_delta_e,Cn_alpha,Cn_beta,Cn_r,Cn_p;
extern float CYo,CY_beta,CY_delta_r,CY_r;
extern float Cmo,Cm_alpha,Cm_delta_e,Cm_delta_a,Cm_delta_r,Cm_beta,Cm_q;
extern float CLo,CL_alpha,CL_delta_e,CL_delta_a,CL_delta_r,CL_beta,CL_q;

//===========Stage flag===================//
//extern int Initial_lift_off_hover;
//extern int all_initial_check_ok;
//extern int vertical_takeoff_mode,vertical_landing_mode,hover_mode;
//extern int one_time_Initial_lift_off_hover,one_time_guidance_hover,one_time_guidance_takeoff,one_time_guidance_landing;
//extern int one_time_guidance_circle,one_time_guidance_cruise;
//extern int fail_safe_mode_hover,fail_safe_mode,fail_safe_mode_land,fail_safe_mode_2;

void Aero_cofficients(float);
void Aero_perturbed_coff(float);
void alpha_exceed_coff(void);
void atmind(float, float*, float*,float*);


