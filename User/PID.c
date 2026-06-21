#include "stm32f10x.h"                  // Device header
#include "PID.h"

void PID_Init(PID_t *p)
{
	p->Target = 0;
	p->Actual = 0;
	p->Out = 0;
	p->Error0 = 0;
	p->Error1 = 0;
	p->ErrorInt = 0;
}

void PID_Update(PID_t *p)
{
	float P, I, D;

	p->Error1 = p->Error0;
	p->Error0 = p->Target - p->Actual;

	P = p->Kp * p->Error0;

	if (p->Ki != 0)
	{
		p->ErrorInt += p->Error0;
	}
	else
	{
		p->ErrorInt = 0;
	}
	I = p->Ki * p->ErrorInt;

	D = p->Kd * (p->Error0 - p->Error1);

	p->Out = P + I + D;

	/* Anti-windup: clamp integral when output saturates */
	if (p->Out > p->OutMax)
	{
		p->Out = p->OutMax;
		if (p->Error0 > 0)
		{
			p->ErrorInt -= p->Error0;
		}
	}
	else if (p->Out < p->OutMin)
	{
		p->Out = p->OutMin;
		if (p->Error0 < 0)
		{
			p->ErrorInt -= p->Error0;
		}
	}
}
