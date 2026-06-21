#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "PID.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

int16_t AX, AY, AZ, GX, GY, GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

float AngleAcc;
float AngleGyro;
float Angle;
float leftspeed, rightspeed;
float AveSpeed, DifSpeed;

uint8_t KeyNum, RunFlag = 1;

int16_t LeftPWM, RightPWM;
int16_t AvePWM, DifPWM;

PID_t AnglePID = {
	.Kp = 6,
	.Ki = 1,
	.Kd = 10,

	.OutMax = 100,
	.OutMin = -100,
};

PID_t SpeedPID = {
	.Kp = 0.13,
	.Ki = 0.10,
	.Kd = 0,

	.OutMax = 10,
	.OutMin = -10,
};

PID_t TurnPID = {
	.Kp = 0.18,
	.Ki = 0.16,     /* 修复: 原为 0,16 逗号运算符导致值变为16 */
	.Kd = 0,

	.OutMax = 50,
	.OutMin = -50,
};

int main(void)
{
	OLED_Init();
	MPU6050_Init();
	BlueSerial_Init();
	LED_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);

	Timer_Init();

	while (1)
	{
		if (RunFlag) { LED_ON(); } else { LED_OFF(); }

		OLED_Clear();
		OLED_Printf(0, 0, OLED_6X8, "  Angle");
		OLED_Printf(0, 8, OLED_6X8, "P:%05.2f", AnglePID.Kp);
		OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", AnglePID.Ki);
		OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", AnglePID.Kd);
		OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", AnglePID.Target);
		OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", Angle);
		OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", AnglePID.Out);
		OLED_Printf(0, 56, OLED_6X8, "GX:%+05d", GX);
		OLED_Printf(50, 0, OLED_6X8, " Speed ");
		OLED_Printf(50, 8, OLED_6X8, "%05.2f", SpeedPID.Kp);
		OLED_Printf(50, 16, OLED_6X8, "%05.2f", SpeedPID.Ki);
		OLED_Printf(50, 24, OLED_6X8, "%05.2f", SpeedPID.Kd);
		OLED_Printf(50, 32, OLED_6X8, "%+05.1f", SpeedPID.Target);
		OLED_Printf(50, 40, OLED_6X8, "%+05.1f", AveSpeed);
		OLED_Printf(50, 48, OLED_6X8, "%+05.0f", SpeedPID.Out);
		OLED_Printf(88, 0, OLED_6X8, " Turn ");
		OLED_Printf(88, 8, OLED_6X8, "%05.2f", TurnPID.Kp);
		OLED_Printf(88, 16, OLED_6X8, "%05.2f", TurnPID.Ki);
		OLED_Printf(88, 24, OLED_6X8, "%05.2f", TurnPID.Kd);
		OLED_Printf(88, 32, OLED_6X8, "%+05.1f", TurnPID.Target);
		OLED_Printf(88, 40, OLED_6X8, "%+05.1f", DifSpeed);
		OLED_Printf(88, 48, OLED_6X8, "%+05.0f", TurnPID.Out);
		OLED_Update();

		if (BlueSerial_RxFlag == 1)
		{
			char *Tag = strtok(BlueSerial_RxPacket, ",");
			if (strcmp(Tag, "key") == 0)
			{
				char *Name = strtok(NULL, ",");
				char *Action = strtok(NULL, ",");

			}
			else if (strcmp(Tag, "slider") == 0)
			{
				char *Name = strtok(NULL, ",");
				char *Value = strtok(NULL, ",");

				if (strcmp(Name, "AngleKp") == 0)
				{
					AnglePID.Kp = atof(Value);
				}
				else if (strcmp(Name, "AngleKi") == 0)
				{
					AnglePID.Ki = atof(Value);
				}
				else if (strcmp(Name, "AngleKd") == 0)
				{
					AnglePID.Kd = atof(Value);
				}
				else if (strcmp(Name, "SpeedKp") == 0)
				{
					SpeedPID.Kp = atof(Value);
				}
				else if (strcmp(Name, "SpeedKi") == 0)
				{
					SpeedPID.Ki = atof(Value);
				}
				else if (strcmp(Name, "SpeedKd") == 0)
				{
					SpeedPID.Kd = atof(Value);
				}
				else if (strcmp(Name, "TurnKp") == 0)
				{
					TurnPID.Kp = atof(Value);   /* 修复: 原错误写入 SpeedPID */
				}
				else if (strcmp(Name, "TurnKi") == 0)
				{
					TurnPID.Ki = atof(Value);   /* 修复: 原错误写入 SpeedPID */
				}
				else if (strcmp(Name, "TurnKd") == 0)
				{
					TurnPID.Kd = atof(Value);   /* 修复: 原错误写入 SpeedPID */
				}
			}
			else if (strcmp(Tag, "joystick") == 0)
			{
				int8_t LH = atoi(strtok(NULL, ","));
				int8_t LV = atoi(strtok(NULL, ","));
				int8_t RH = atoi(strtok(NULL, ","));
				int8_t RV = atoi(strtok(NULL, ","));

				SpeedPID.Target = LV / 25.0;
				TurnPID.Target = RH / 25.0;
			}

			BlueSerial_RxFlag = 0;
		}

		BlueSerial_Printf("[plot,%f,%f]", SpeedPID.Target, AveSpeed);
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t CountAngle, CountSpeed;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		/* ---- 角度环：1kHz中断, 10分频 = 100Hz ---- */
		CountAngle++;
		if (CountAngle >= 10)
		{
			CountAngle = 0;

			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

			/* 陀螺仪零偏校准 */
			GX -= 46;

			/* 加速度计计算倾角 */
			AngleAcc  = atan2(AY, AZ) / 3.14159 * 180;
			AngleAcc -= 0.6;

			/* 陀螺仪积分角度 */
			AngleGyro = Angle + GX / 32768.0 * 2000 * 0.01;

			/* 互补滤波融合 */
			float Alpha = 0.01;
			Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro;

			/* 倾倒保护：超过±50度则停机 */
			if (Angle > 50 || Angle < -50)
			{
				RunFlag = 0;
			}

			if (RunFlag)
			{
				/* 角度环PD控制 */
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				AvePWM = -AnglePID.Out;

				/* 左右轮PWM混合 */
				LeftPWM = AvePWM + DifPWM / 2;
				RightPWM = AvePWM - DifPWM / 2;

				/* PWM限幅 */
				if (LeftPWM > 100) { LeftPWM = 100; }
				else if (LeftPWM < -100) { LeftPWM = -100; }
				if (RightPWM > 100) { RightPWM = 100; }
				else if (RightPWM < -100) { RightPWM = -100; }

				Motor_SetPWM(1, LeftPWM);
				Motor_SetPWM(2, RightPWM);
			}
			else
			{
				Motor_SetPWM(1, 0);
				Motor_SetPWM(2, 0);
			}
		}

		/* ---- 速度环+转向环：1kHz中断, 50分频 = 20Hz ---- */
		CountSpeed++;
		if (CountSpeed >= 50)
		{
			CountSpeed = 0;

			/* 读取编码器并计算轮速 */
			leftspeed = Encoder_Get(1) / 44.0 / 0.05 / 9.27666;
			rightspeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;

			AveSpeed = (leftspeed + rightspeed) / 2;
			DifSpeed = leftspeed - rightspeed;

			if (RunFlag)
			{
				/* 速度环PI → 输出作为角度环目标 */
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = -SpeedPID.Out;

				/* 转向环PID → 差速PWM */
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;           /* 修复: 原为 DifSpeed=TurnPID.Target */
			}
		}

		/* 记录定时器计数值用于调试 */
		TimerCount = TIM_GetCounter(TIM1);
	}
}
