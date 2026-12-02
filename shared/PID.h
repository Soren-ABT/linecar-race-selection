#ifndef __PID_H
#define __PID_H

typedef struct
{
	float Kp;			//比例系数
	float Ki;			//积分系数，单位 占空比/(rpm*s)
	float Kd;			//微分系数
	float Ts;			//采样周期，单位 s
	float OutMin;		//输出下限
	float OutMax;		//输出上限
	float IsepErr;		//积分分离阈值，误差超过它就不积分，0 表示关闭
	float DAlpha;		//微分一阶低通系数 0~1，越小越平滑
	float Integ;		//积分累计值（内部用）
	float PrevMeas;		//上次测量值（内部用）
	float DState;		//滤波后的微分值（内部用）
} PID_t;

void  PID_Init(PID_t *p, float Kp, float Ki, float Kd, float Ts, float OutMin, float OutMax);
void  PID_Reset(PID_t *p, float Meas);
float PID_Calc(PID_t *p, float Set, float Meas);

#endif
