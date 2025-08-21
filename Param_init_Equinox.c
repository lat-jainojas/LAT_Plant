#include "plant.h"
#include "common_variable.h"

void v_param_init_Equinox()
{
	g    = 9.80865;		// m/sec^2
	c    = 0.3;      // mean aerodynamic chord
	mass = 60.0;     	// mass in kgs
	e    = 0.9;      	// ostwald efficiency factor
	s    = 0.9;		// reference area in m^2
	b    = 3.0;			// full span of wing in m

	// s = length *breadth * percentage of this top surface area that has surface and not holes * sin(tilt angle)
	Ix = 3.70304, Iy = 4.20697, Iz = 7.10768, Ixy = 0.008891*0, Ixz = 0.398*0, Iyz = 0.001247*0;  // kgm^2
/************************************************************************/

// Equinox Data Collected by Ishan on 12 Aug 2025, voltage = 47 volt, all SI unit below even for RPM
// pwm2thrust =

//    1.6696e-04  -3.7778e-01   2.1257e+02

// pwm2rpm =

//   -1.8553e-04   2.6494e+00  -2.7145e+03

// rpm2thrust =

//    4.0643e-05  -8.5114e-03  -5.1978e-02

// thrust2rpm =

//     -0.1400    26.0018   309.4747

// rpm2current =

//    6.5706e-05  -5.2222e-02   1.1263e+01

/*
	//% thrust factor
	b1 = 0.10732;
	//% torque factor
	d1 = 0.00475;
	*/
	
	b1 = 4.0643e-05;//0.000075823f;
	b1_fwv = 4.0643e-05;// 0.000075823f;
	//% torque factor
	d1 = 4.0643e-05/1000.0; // we dont dont have torque vs rpm model for equinox edf so assuming a very small number
	d1_fwv = 4.0643e-05/1000.0;

	//define aerodynamic coefficients related to aero angles
    vehicle.CLo = 0.262f; vehicle.CL_alpha = 5.33f; vehicle.CL_q = 6.027f;
    vehicle.CDo = 0.0446f; vehicle.CD_alpha = 0.369f;
    vehicle.CYo = 0.0f; vehicle.CY_beta = -0.23f; vehicle.CY_p = 0.0f; vehicle.CY_r = 0.128f;

    vehicle.Clo = 0.0f; vehicle.Cl_beta = -0.057f;  vehicle.Cl_p = -0.567f; vehicle.Cl_r = 0.203f;
    vehicle.Cmo = 0.064f; vehicle.Cm_alpha = -1.2f; vehicle.Cm_q = -16.84f;
    vehicle.Cno = 0.0f; vehicle.Cn_beta = 0.047f;  vehicle.Cn_p = -0.084f; vehicle.Cn_r = -0.054f;
}
