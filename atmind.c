#include <math.h>
#include <math_util.h>
#include <stdlib.h>

void atmind(float H,float* press,float* vs, float* den)
{
	float HTLVL[] = {0.0f, 16.0f, 46.0f, 52.0f, 75.0f, 80.0f};
	float ALPHA[] = {0.0f, 6.5f, -2.3f, 0.0f, 3.0f, 0.0f};
	float TEMPC[] = {0.0f, -74.0f, -5.0f, -5.0f, -74.0f, 74.0f };
	float TEMPA[] = {0.0f, 199.15, 268.15, 268.15, 199.15, 347.15};
	float AK[] = {0.0, 0.110331, 0.134030E-02, 0.624933E-03, 0.212466E-04, 0.902553E-05};
	float C = 0.0f;
	float rho_atmind = 0.0f, TEMP = 0.0f;
	float TEMPK  = 0.0f;
	float VELOS  = 0.0f;
	float PRESSO = 1005.0f;
	float TEMPOA = 303.15f;
	float TEMPOC = 30.0f;
	float TCONCA = 273.15f;
	float CONS   = 34.1f;
	float GAMMA  = 1.4f;
	float R      = 287.05307;
	float HHH    = H/1000;
	float press_var = 0.0f;
	int I = 0, J = 0;

	if(HHH > 80.0)
	{
		HHH = 79.99;
	}
	if(HHH <= HTLVL[1])
	{
		TEMP = TEMPOC-ALPHA[1]*HHH;
		TEMPK = TEMP+TCONCA;
		press_var = PRESSO*(powf((TEMPK/TEMPOA),(CONS/ALPHA[1])));
	}

	if(HHH > HTLVL[1])
	{
		for(I = 2; I < 6; I++)
		{
			if (HHH < HTLVL[I])
			{
				J = I-1;
				TEMP = TEMPC[J] - (ALPHA[I]*(HHH-HTLVL[J]));
				TEMPK = TEMP + TCONCA;
				if(fabsf(ALPHA[I]) < 0.01)
				{
					C = (HHH - HTLVL[J])/ TEMPA[J];
					press_var = (PRESSO * AK[J])* expf(-CONS * C);
				}
				else
				{
					press_var = (PRESSO * AK[J])*( powf((TEMPK/TEMPA[J]),(CONS/ALPHA[I])));
					break;
				}
			}
		}
	}
	press_var  = press_var*100;
	*press     = press_var;
	rho_atmind = (press_var/R)/TEMPK;
	VELOS      = sqrtf(GAMMA*R*TEMPK);
	*vs        = VELOS;
	*den       = rho_atmind;
}
