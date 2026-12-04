/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef struct
{
	float Kp;     //比例系数
	float Ki;
	float UpLimitOutput; //输出上限
	float DownLimitOutput;  //输出下限
	float Integral;         //积分累加

}PI_Struct;

typedef struct
{
	float E_alpha;
	float E_beta;
}E_struct;

typedef struct
{
	float alpha;
	float beta;
}alpha_beta;

typedef struct
{
	alpha_beta I;
	float Id;
	float Iq;
	float Ud;
	float Uq;
	alpha_beta U;
	float ia;
	float ib;
	float ic;

}FOC_s;

typedef struct
{
	float k;  //饱和函数斜率
	float a;  //饱和函数拐点
}sat_s;

typedef struct
{
	float hat_i_alpha;  //观测的alpha电流
	float hat_i_beta;  //观测的beta电流

	float hat_omega_e;

	E_struct E_em;  //估计值

	E_struct E_hat_filter;

	E_struct Zeta;

	float theta;
	float theta_pre;
	float omega;
	float K_speed;
	uint16_t d_theta_cnt;
	uint16_t CNT_MAX;
	float omega_ave;
	float omega_sec;
	float f_second_speed;
	float f_speed; //速度一阶低通截止频率
	float f_e_filter;

	sat_s sat_param;

	float Stop_Fre;  //截止频率系数  = Fc / fpwm
}SMO_s;

typedef struct
{
	float theat_hat;
	float omega_hat;
}PLL_out;

typedef struct
{
	PI_Struct PLL_PI;
	PLL_out Angle_Omega;  //输出结果
	float Stop_Fre;   //速度一阶滤波截止频率
	float E_mag_max;
}PLL_s;

typedef struct
{
	uint16_t CNT;   //同步时间，CNT * Ts
	float omega_e_limit;  //开环加速度限值
	float alpha;    //切换过程角度平滑系数
	float acc;   //开环加速度
	uint16_t CNT_MAX;//同步时间最大值
	float I_d_Aligment;
	float I_q_Aligment;
	float i_q_Ramp;
	float I_q_STABLIZED;
	float T_stablized;    //稳态平滑过渡时间
	float theta;
	float omega;
	float I_q_CloseLoop;
	uint16_t SpeedCNT;
	uint16_t SpeedCNTMAX;

}OPENLOOP_s;

typedef struct
{
	uint16_t ALIGNMENT_CNT;
	uint16_t ALIGNMENT_CNT_MAX;
	uint16_t INJECT_CNT;
	uint16_t INJECT_CNT_MAX;
	uint16_t READ_CNT_MAX;
	uint16_t RAMP_CNT;
	uint16_t RAMP_CNT_MAX;
	uint16_t STABLIZED_CNT;
	uint16_t STABLIZED_CNT_MAX;
	uint16_t CLOSELOOP_CNT;
	uint16_t CLOSELOOP_CNT_MAX;
	uint16_t STOP_CNT;
	uint16_t STOP_CNT_MAX;
	uint16_t SpeedCNT;
	uint16_t SpeedCNT_MAX;
	float alpha;
	float speed;
	float Id_Inject_Po_MAX;
	float Id_Inject_Ne_MAX;
	uint8_t IF_POSI;
	uint16_t SpeedAcc;

}HFiToSMO_s;




/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern PI_Struct Id_PI_struct, Iq_PI_struct, Speed_PI_struct;

extern FOC_s FOC_param;

extern SMO_s SMO_param;

extern PLL_s PLL_param;

extern OPENLOOP_s OPENLOOP_param;

extern float theta_e;
extern float Ts;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define IW_Pin GPIO_PIN_1
#define IW_GPIO_Port GPIOC
#define IU_Pin GPIO_PIN_2
#define IU_GPIO_Port GPIOC
#define LED1_Pin GPIO_PIN_12
#define LED1_GPIO_Port GPIOB
#define TIM1N_Pin GPIO_PIN_13
#define TIM1N_GPIO_Port GPIOB
#define TIM2N_Pin GPIO_PIN_14
#define TIM2N_GPIO_Port GPIOB
#define TIM3N_Pin GPIO_PIN_15
#define TIM3N_GPIO_Port GPIOB
#define TIM1_Pin GPIO_PIN_8
#define TIM1_GPIO_Port GPIOA
#define TIM12_Pin GPIO_PIN_9
#define TIM12_GPIO_Port GPIOA
#define TIM13_Pin GPIO_PIN_10
#define TIM13_GPIO_Port GPIOA
#define RST__Pin GPIO_PIN_11
#define RST__GPIO_Port GPIOA
#define FLY__Pin GPIO_PIN_12
#define FLY__GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */
#define CURRENT_GAIN 0.01221f  //(3.3/4095) / 66 *1000Vref = 3.3V, 12bit ADC,2^12-1 = 4095, 66mV/A;
#define CURRENT_FILTER_ALPHA 0.2f
//#define Lq 0.000295f
#define Lq 0.0014f
//#define Ld 0.000295f
#define Ld 0.0007f
#define R  0.35f
#define flux 0.0106154f
#define sqrt_3 1.732051f
#define OneDivSqrt3 1.0f / sqrt_3
#define R_div_Ld R/Ld     //R / Ld
#define R_div_Lq R/Ld     //R / Lq
#define Div_Ld 1.0f/Ld
//#define Ld_Lq_Div_Ld (Ld - Lq) / Ld
#define DegPi 180.0f
#define Udc 270.0f
#define OneDivUdc 1.0f / Udc
#define I_Udc 1.0f / Udc

#ifndef pi
#define pi 3.1415927f
#endif

#define OneDivPI 1.0f / pi

#ifndef TWO_PI
#define TWO_PI 2.0f * pi
#endif

#ifndef HALF_PI
#define HALF_PI pi / 2.0f
#endif

#define SMO_FRE_MIN 0.005f
#define SMO_K_MIN 1.0f
#define E_MIN 0.01f
#define HFI_ENABLE 1


#define H 50    //Gain of SMO

static inline float wrap_0_2pi(float angle)
{
	while(angle >= TWO_PI) angle -= TWO_PI;
	while(angle < 0.0f) angle += TWO_PI;
	return angle;
}
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
