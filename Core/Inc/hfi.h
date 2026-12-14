/*
 * hfi.h
 *
 *  Created on: 2026年11月25日
 *      Author: fan9ya
 */

#ifndef INC_HFI_H_
#define INC_HFI_H_

#include "main.h"

#define HFI_VOLTAGE 12.0f
#define ONE_BY_HFI_VOLTAGE 1.0f / HFI_VOLTAGE
#define HFI_SAMPLE_POINT 16
#define HFI_TAB 32 / HFI_SAMPLE_POINT
#define HFI_TRUE 1
#define HFI_FALSE 0

typedef enum{
	HFI_V1 = 0,
	HFI_V7,
	HFI_START,
}HFI_MODE;

typedef struct{
	uint8_t k;  //第k个方向注入
	float prev_sample;  //上一次电流采样值
	uint8_t is_sample_n;  //是否正半周
	uint8_t HFI_ready;   //是否可进行fft
	float buffer[HFI_SAMPLE_POINT];   //收集的fft数据
	uint16_t fre;       //注入正弦频率
	float V_alpha;
	float V_beta;
	float angle;
	uint8_t start_sample;
	uint8_t sample_cnt;
	uint8_t flip_cnt;
	uint8_t is_rotor_dirction_done;   //转子极性辨识是否完成
}HFI_s;

typedef struct{
	float angle;
	float omega;
	PI_Struct HFI_PLL_PI;
	float StopFre;
}HFI_PLL_s;

typedef struct{
	float b0, b1, b2, a1, a2;
	float z1, z2;
}BPF_t;

typedef struct{
	BPF_t BPF_p;
	float Re;
	float Im;
	float alpha;
	uint8_t k;
	float Valpha;
	float Vbeta;
	HFI_PLL_s HFI_PLL_p;
	float error;
}HD_t;

typedef struct{
	HFI_PLL_s PLL;
	uint8_t Is_Positive;
	float Vd;
	float Ialpha;
	float Ibeta;
	float Iq;
	float error;
	float Valpha;
	float Vbeta;
	float theta;

}SW_t;

extern HFI_s HFI_p;
extern HFI_PLL_s HFI_PLL_p;
extern HD_t HD_p;
extern SW_t SW_p;

void HFI_Init(void);
void HFI_process(float ialpha,float ibeta);
void HFI_update(void);
void HFI_PLL_Init(void);
void HFI_PLL(HFI_PLL_s* PLL_p, float error, float dt);
void HD_Init(void);
void HFI_HD_Update(float Ialpha, float Ibeta, float dt);
void SW_Init(void);
void Square_Wave_Injection(float dt);

#endif /* INC_HFI_H_ */
