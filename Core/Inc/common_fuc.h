/*
 * common_fuc.h
 *
 *  Created on: 2026年11月12日
 *      Author: fan9ya
 */

#ifndef INC_COMMON_FUC_H_
#define INC_COMMON_FUC_H_
#include "main.h"
#include "math.h"

#define s16 short
#define s32 int
#define u16 unsigned short
#define u32 unsigned int
#define u8 unsigned char
#define s8 char



typedef struct
{
	s16 qI_Component1;
	s16 qI_Component2;
} Curr_Components;  //电流值结构体

typedef struct
{
  s16 qV_Component1;
  s16 qV_Component2;
} Volt_Components;

typedef struct     //电压值结构体
{
  s16 hCos;
  s16 hSin;
} Trig_Components;  //存放角度sin和cos函数值的结构体

typedef struct
{
    s16 hKp_Gain;			   //比例系数
    u16 hKp_Divisor;		   //比例系数因子
    s16 hKi_Gain;		       //积分系数
    u16 hKi_Divisor;  	       //积分系数因子
    s16 hLower_Limit_Output;   //总输出下限
    s16 hUpper_Limit_Output;   //总输出上限
    s32 wLower_Limit_Integral; //积分项下限
    s32 wUpper_Limit_Integral; //积分项上限
    s32 wIntegral;			   //积分累积和
    s16 hKd_Gain;			   //微分系数
    u16 hKd_Divisor;		   //微分系数因子
    s32 wPreviousError;	       //上次误差
} PID_Struct_t;

extern Curr_Components Stat_Curr_a_b;
extern Curr_Components Stat_Curr_alfa_beta;
extern Curr_Components Stat_Curr_q_d;
extern Curr_Components Stat_Curr_q_d_ref_ref;   //电流环的给定值，用于电流环Id,Iq和前馈电流控制的给定值
extern Volt_Components Stat_Volt_q_d;
extern Volt_Components Stat_Volt_alfa_beta;

extern PID_Struct_t PID_Torque_InitStructure;
extern PID_Struct_t PID_Flux_InitStructure;
extern PID_Struct_t PID_Speed_InitStructure;

#define S16_MAX    ((s16)32767)
#define S16_MIN    ((s16)-32768)

void PID_S16_Init (PID_Struct_t *PID_Torque, PID_Struct_t *PID_Flux, PID_Struct_t *PID_Speed);
void FOC_Model(void);

void limit_volt(float *vd, float *vq, float vmax);
float PI_Controller(float input,PI_Struct *PI, float dt);
void SVPWM(float Ualpha,float Ubeta);
float sat(float i);    //饱和函数

#endif /* INC_COMMON_FUC_H_ */
