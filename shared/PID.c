#include "PID.h"

/**
  * 函    数：PID初始化
  * 参    数：Kp Ki Kd 三个系数；Ts 采样周期(s)；OutMin OutMax 输出限幅
  * 返 回 值：无
  */
void PID_Init(PID_t *p, float Kp, float Ki, float Kd, float Ts, float OutMin, float OutMax)
{
	p->Kp = Kp;
	p->Ki = Ki;
	p->Kd = Kd;
	p->Ts = Ts;
	p->OutMin = OutMin;
	p->OutMax = OutMax;
	p->IsepErr = 0.0f;
	p->DAlpha = 1.0f;
	p->Integ = 0.0f;
	p->PrevMeas = 0.0f;
	p->DState = 0.0f;
}

/**
  * 函    数：PID复位
  * 参    数：Meas 当前测量值，用它初始化微分的历史值，避免第一次算微分时冲击
  * 返 回 值：无
  */
void PID_Reset(PID_t *p, float Meas)
{
	p->Integ = 0.0f;
	p->PrevMeas = Meas;
	p->DState = 0.0f;
}

/**
  * 函    数：PID计算一次
  * 参    数：Set 设定值，Meas 测量值
  * 返 回 值：限幅后的输出
  * 说    明：位置式 PI + 微分先行
  */
float PID_Calc(PID_t *p, float Set, float Meas)
{
	float Err = Set - Meas;
	float D, PTerm, IMin, IMax, Out;
	
	/*微分：对测量值求导，再做一阶低通。设定值突变时不会产生微分冲击*/
	D = (Meas - p->PrevMeas) / p->Ts;
	p->PrevMeas = Meas;
	p->DState += (D - p->DState) * p->DAlpha;
	
	/*比例*/
	PTerm = p->Kp * Err;
	
	/*积分分离：误差太大时不积分，防止刚起步就把积分顶满*/
	if (p->IsepErr <= 0.0f || (Err < p->IsepErr && Err > -p->IsepErr))
	{
		p->Integ += p->Ki * Err * p->Ts;
	}
	
	/*积分限幅：保证 P+I 不超出输出范围，这是最常用的抗积分饱和办法*/
	IMin = p->OutMin - PTerm;
	IMax = p->OutMax - PTerm;
	if (p->Integ > IMax) p->Integ = IMax;
	if (p->Integ < IMin) p->Integ = IMin;
	
	/*输出*/
	Out = PTerm + p->Integ - p->Kd * p->DState;
	
	if (Out > p->OutMax) Out = p->OutMax;
	if (Out < p->OutMin) Out = p->OutMin;
	
	return Out;
}
