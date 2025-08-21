//#include <stdio.h>
//#include <math.h>
//
//void v_lla2ned(float lla_pos[3], float lla_0[3], int flag_earth_model, float nedPos[3]);
//void v_lla2ecef(float lla_pos[3], float ecef_pos[3]);
//void v_lla2ned_d(double lla_pos[3], double lla_0[3], int flag_earth_model, double nedPos[3]);
//void v_lla2ecef_d(double lla_pos[3], double ecef_pos[3]);
//
//int main_t()
//{
//  int lat = 239756734;
//  int lon = 719756734;
//
//  int lat0 =  239656734;
//  int lon0 =  724562344;
//
//  float lla_posf[3]={0.0};
//  float lla_0f[3]={0.0};
//  float nedPos[3] ={0.0};
//
//  lla_posf[0] = ((float)(lat))/10000000.000000;
//  lla_posf[1] = ((float)(lon))/10000000.000000;
//  lla_posf[2] = 619.2345 ;
//
//  lla_0f[0] = ((float)(lat0))/10000000.000000;
//  lla_0f[1] = ((float)(lon0))/10000000.000000;
//  lla_0f[2] =  69.2345;
//
//  v_lla2ned(lla_posf,lla_0f, 0, nedPos);
//
//  printf("xf=%0.4f  yf = %0.4f   zf = %0.4f \n",nedPos[0],nedPos[1], nedPos[2] );
//
//
//
//
//  double lla_posd[3]={0.0};
//  double lla_0d[3]={0.0};
//  double nedPos_d[3] ={0.0};
//
//  lla_posd[0] = ((double)(lat))/10000000.000000;
//  lla_posd[1] = ((double)(lon))/10000000.000000;
//  lla_posd[2] = 619.2345 ;
//
//  lla_0d[0] = ((double)(lat0))/10000000.000000;
//  lla_0d[1] = ((double)(lon0))/10000000.000000;
//  lla_0d[2] =  69.2345;
//
//  v_lla2ned_d(lla_posd,lla_0d, 0, nedPos_d);
//
//  printf("xd=%0.4lf  yd = %0.4lf   zd = %0.4lf \n",nedPos_d[0],nedPos_d[1], nedPos_d[2] );
//
//
//    return 0;
//}
//
//
//void v_lla2ned(float lla_pos[3], float lla_0[3], int flag_earth_model, float nedPos[3])
//{
//
//	float ecef_pos[3] = {0.0};
//	float ecef_0[3] = {0.0};
//
//	switch (flag_earth_model)
//	{
//	case 0: /*ELLIPSOID*/
//
//		/*lla2ECEF*/
//		v_lla2ecef( lla_pos,  ecef_pos);
//		v_lla2ecef( lla_0,  ecef_0);
//
//		float ecefPosWithENUOrigin[3] = {0.0f};
//		ecefPosWithENUOrigin[0] = ecef_pos[0] - ecef_0[0];
//		ecefPosWithENUOrigin[1] = ecef_pos[1] - ecef_0[1];
//		ecefPosWithENUOrigin[2] = ecef_pos[2] - ecef_0[2];
//
//		float x, y, z;
//		x = ecefPosWithENUOrigin[0];
//		y = ecefPosWithENUOrigin[1];
//		z = ecefPosWithENUOrigin[2];
//
//		float phi = lla_0[0];
//		float lambda = lla_0[1];
//		float tmp, uEast, vNorth, wUp;
//
//		uEast  = -sin(lambda / 57.2957795130823f)  * x   + cos(lambda / 57.2957795130823f) * y;
//		tmp    =  cos(lambda / 57.2957795130823f)  * x   + sin(lambda / 57.2957795130823f) * y;
//		vNorth = -sin(phi / 57.2957795130823f)     * tmp + cos(phi / 57.2957795130823f)   * z;
//		wUp    =  cos(phi / 57.2957795130823f)     * tmp + sin(phi / 57.2957795130823f)   * z;
//
//		nedPos[0] = vNorth;
//		nedPos[1] = uEast;
//		nedPos[2] = wUp;
//
//		break;
//
//
//	case 1:/*FLAT*/
//	    /*empty statement to allow for declaring variable below label, here label is case 1: line and c doesnt allow declaring variable below label*/;
//
//		float f1  = 0.00335281066474748f;
//		/**equatorial radius*/
//		float R =  6378137.0f;
//
//		float dLat = lla_pos[0] - lla_0[0];
//		float dLon = lla_pos[1] - lla_0[1];
//		printf("%f dLat\n", dLat);
//		printf("%f dLon\n", dLon);
//
//
//
//		float Rn = R / sqrtf(1.0f - (2.0f * f1 - f1 * f1) * sin(lla_0[0] / 57.2957795130823f) * sin(lla_0[0] / 57.2957795130823f));
//		printf("%f Rn\n", Rn);
//
//
//	        float Rm = Rn * ((1.0f - (2.0f * f1 - f1 * f1)) / (1.0f - (2.0f * f1 - f1 * f1) * sin(lla_0[0] / 57.2957795130823f) * sin(lla_0[0] / 57.2957795130823f)));
//	        printf("%f Rm[0]\n", Rm);
//
//		float dNorth = dLat / ((57.2957795130823f)*atanf(1.0f / Rm));
//		float dEast = dLon / ((57.2957795130823f)*atanf(1.0f / (Rn * cos(lla_0[0] / 57.2957795130823f))));
//
//		nedPos[0] = dNorth;
//		nedPos[1] = dEast;
//		nedPos[2] = -lla_pos[2] + lla_0[2];
//
//
//		break;
//
//	}
//
//
//
//}
//
//
//
//void v_lla2ecef(float lla_pos[3], float ecef_pos[3])
//{
//	float a = 6378137.0f; /*semi major axis*/
//	float f = 1.0f/ 298.257223563f; /*flattening*/
//	//float mu = 398600500000000.0f;/*Gravitational Constant(m3/s2)*/
//	//float w = 0.000072921151467f;/*Angular speed of earth*/
//
//
//
//	/*geodetic to cylindrical*/
//	float sinphi = sin(lla_pos[0] / 57.2957795130823f);
//	float cosphi = cos(lla_pos[0] / 57.2957795130823f);
//
//
//	float e2;
//	float N;
//	float rho;
//	float z;
//
//	float h = lla_pos[2];
//
//
//	e2 = f * (2.0f - f);
//	N  = a / sqrtf(1.0f - e2 * sinphi * sinphi);
//	rho = (N + h) * cosphi;
//	z = (N * (1.0f - e2) + h) * sinphi;
//
//
//	ecef_pos[0] = rho * cos(lla_pos[1] / 57.2957795130823f);
//	ecef_pos[1] = rho * sin(lla_pos[1] / 57.2957795130823f);
//	ecef_pos[2] = z;
//}
//
//
//
//void v_lla2ned_d(double lla_pos[3], double lla_0[3], int flag_earth_model, double nedPos[3])
//{
//
//	double ecef_pos[3] = {0.0};
//	double ecef_0[3] = {0.0};
//
//	switch (flag_earth_model)
//	{
//	case 0: /*ELLIPSOID*/
//
//		/*lla2ECEF*/
//		v_lla2ecef_d( lla_pos,  ecef_pos);
//		v_lla2ecef_d( lla_0,  ecef_0);
//
//		double ecefPosWithENUOrigin[3] = {0.0f};
//		ecefPosWithENUOrigin[0] = ecef_pos[0] - ecef_0[0];
//		ecefPosWithENUOrigin[1] = ecef_pos[1] - ecef_0[1];
//		ecefPosWithENUOrigin[2] = ecef_pos[2] - ecef_0[2];
//
//		double x, y, z;
//		x = ecefPosWithENUOrigin[0];
//		y = ecefPosWithENUOrigin[1];
//		z = ecefPosWithENUOrigin[2];
//
//		double phi = lla_0[0];
//		double lambda = lla_0[1];
//		double tmp, uEast, vNorth, wUp;
//
//		uEast  = -sin(lambda / 57.2957795130823f)  * x   + cos(lambda / 57.2957795130823f) * y;
//		tmp    =  cos(lambda / 57.2957795130823f)  * x   + sin(lambda / 57.2957795130823f) * y;
//		vNorth = -sin(phi / 57.2957795130823f)     * tmp + cos(phi / 57.2957795130823f)   * z;
//		wUp    =  cos(phi / 57.2957795130823f)     * tmp + sin(phi / 57.2957795130823f)   * z;
//
//		nedPos[0] = vNorth;
//		nedPos[1] = uEast;
//		nedPos[2] = wUp;
//
//		break;
//
//
//	case 1:/*FLAT*/
//	    /*empty statement to allow for declaring variable below label, here label is case 1: line and c doesnt allow declaring variable below label*/;
//
//		double f1  = 0.00335281066474748f;
//		/**equatorial radius*/
//		double R =  6378137.0f;
//
//		double dLat = lla_pos[0] - lla_0[0];
//		double dLon = lla_pos[1] - lla_0[1];
//		printf("%f dLat\n", dLat);
//		printf("%f dLon\n", dLon);
//
//
//
//		double Rn = R / sqrtf(1.0f - (2.0f * f1 - f1 * f1) * sin(lla_0[0] / 57.2957795130823f) * sin(lla_0[0] / 57.2957795130823f));
//		printf("%f Rn\n", Rn);
//
//
//	        double Rm = Rn * ((1.0f - (2.0f * f1 - f1 * f1)) / (1.0f - (2.0f * f1 - f1 * f1) * sin(lla_0[0] / 57.2957795130823f) * sin(lla_0[0] / 57.2957795130823f)));
//	        printf("%f Rm[0]\n", Rm);
//
//		double dNorth = dLat / ((57.2957795130823f)*atanf(1.0f / Rm));
//		double dEast = dLon / ((57.2957795130823f)*atanf(1.0f / (Rn * cos(lla_0[0] / 57.2957795130823f))));
//
//		nedPos[0] = dNorth;
//		nedPos[1] = dEast;
//		nedPos[2] = -lla_pos[2] + lla_0[2];
//
//
//		break;
//
//	}
//
//
//
//}
//
//
//
//void v_lla2ecef_d(double lla_pos[3], double ecef_pos[3])
//{
//	double a = 6378137.0f; /*semi major axis*/
//	double f = 1.0f/ 298.257223563f; /*flattening*/
//	//double mu = 398600500000000.0f;/*Gravitational Constant(m3/s2)*/
//	//double w = 0.000072921151467f;/*Angular speed of earth*/
//
//
//
//	/*geodetic to cylindrical*/
//	double sinphi = sin(lla_pos[0] / 57.2957795130823f);
//	double cosphi = cos(lla_pos[0] / 57.2957795130823f);
//
//
//	double e2;
//	double N;
//	double rho;
//	double z;
//
//	double h = lla_pos[2];
//
//
//	e2 = f * (2.0f - f);
//	N  = a / sqrtf(1.0f - e2 * sinphi * sinphi);
//	rho = (N + h) * cosphi;
//	z = (N * (1.0f - e2) + h) * sinphi;
//
//
//	ecef_pos[0] = rho * cos(lla_pos[1] / 57.2957795130823f);
//	ecef_pos[1] = rho * sin(lla_pos[1] / 57.2957795130823f);
//	ecef_pos[2] = z;
//}
