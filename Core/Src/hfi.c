/*
 * hfi.c
 *
 *  Created on: 2026年11月25日
 *      Author: fan9ya
 */
#include "hfi.h"
#include "math.h"
#include "foc_math.h"
#include "common_fuc.h"

HFI_s HFI_p;
HFI_PLL_s HFI_PLL_p;
HD_t HD_p;
SW_t SW_p;

// sin(2π·k/32), k = 0, 1, ..., 31
const float sin_32_1[] = {
    0.000000,   // k=0:  sin(0°) = 0
    0.195090,   // k=1:  sin(11.25°) ≈ 0.195
    0.382683,   // k=2:  sin(22.5°) ≈ 0.383
    0.555570,   // k=3:  sin(33.75°) ≈ 0.556
    0.707107,   // k=4:  sin(45°) = √2/2 ≈ 0.707
    0.831470,   // k=5:  sin(56.25°) ≈ 0.831
    0.923880,   // k=6:  sin(67.5°) ≈ 0.924
    0.980785,   // k=7:  sin(78.75°) ≈ 0.981
    1.000000,   // k=8:  sin(90°) = 1
    0.980785,   // k=9:  sin(101.25°) ≈ 0.981
    0.923880,   // k=10: sin(112.5°) ≈ 0.924
    0.831470,   // k=11: sin(123.75°) ≈ 0.831
    0.707107,   // k=12: sin(135°) ≈ 0.707
    0.555570,   // k=13: sin(146.25°) ≈ 0.556
    0.382683,   // k=14: sin(157.5°) ≈ 0.383
    0.195090,   // k=15: sin(168.75°) ≈ 0.195
    0.000000,   // k=16: sin(180°) = 0
    -0.195090,  // k=17: sin(191.25°) ≈ -0.195
    -0.382683,  // k=18: sin(202.5°) ≈ -0.383
    -0.555570,  // k=19: sin(213.75°) ≈ -0.556
    -0.707107,  // k=20: sin(225°) ≈ -0.707
    -0.831470,  // k=21: sin(236.25°) ≈ -0.831
    -0.923880,  // k=22: sin(247.5°) ≈ -0.924
    -0.980785,  // k=23: sin(258.75°) ≈ -0.981
    -1.000000,  // k=24: sin(270°) = -1
    -0.980785,  // k=25: sin(281.25°) ≈ -0.981
    -0.923880,  // k=26: sin(292.5°) ≈ -0.924
    -0.831470,  // k=27: sin(303.75°) ≈ -0.831
    -0.707107,  // k=28: sin(315°) ≈ -0.707
    -0.555570,  // k=29: sin(326.25°) ≈ -0.556
    -0.382683,  // k=30: sin(337.5°) ≈ -0.383
    -0.195090   // k=31: sin(348.75°) ≈ -0.195
};

// cos(2π·k/32), k = 0, 1, ..., 31
const float cos_32_1[] = {
    1.000000,   // k=0:  cos(0°) = 1
    0.980785,   // k=1:  cos(11.25°) ≈ 0.981
    0.923880,   // k=2:  cos(22.5°) ≈ 0.924
    0.831470,   // k=3:  cos(33.75°) ≈ 0.831
    0.707107,   // k=4:  cos(45°) ≈ 0.707
    0.555570,   // k=5:  cos(56.25°) ≈ 0.556
    0.382683,   // k=6:  cos(67.5°) ≈ 0.383
    0.195090,   // k=7:  cos(78.75°) ≈ 0.195
    0.000000,   // k=8:  cos(90°) = 0
    -0.195090,  // k=9:  cos(101.25°) ≈ -0.195
    -0.382683,  // k=10: cos(112.5°) ≈ -0.383
    -0.555570,  // k=11: cos(123.75°) ≈ -0.556
    -0.707107,  // k=12: cos(135°) ≈ -0.707
    -0.831470,  // k=13: cos(146.25°) ≈ -0.831
    -0.923880,  // k=14: cos(157.5°) ≈ -0.924
    -0.980785,  // k=15: cos(168.75°) ≈ -0.981
    -1.000000,  // k=16: cos(180°) = -1
    -0.980785,  // k=17: cos(191.25°) ≈ -0.981
    -0.923880,  // k=18: cos(202.5°) ≈ -0.924
    -0.831470,  // k=19: cos(213.75°) ≈ -0.831
    -0.707107,  // k=20: cos(225°) ≈ -0.707
    -0.555570,  // k=21: cos(236.25°) ≈ -0.556
    -0.382683,  // k=22: cos(247.5°) ≈ -0.383
    -0.195090,  // k=23: cos(258.75°) ≈ -0.195
    -0.000000,  // k=24: cos(270°) = 0
    0.195090,   // k=25: cos(281.25°) ≈ 0.195
    0.382683,   // k=26: cos(292.5°) ≈ 0.383
    0.555570,   // k=27: cos(303.75°) ≈ 0.556
    0.707107,   // k=28: cos(315°) ≈ 0.707
    0.831470,   // k=29: cos(326.25°) ≈ 0.831
    0.923880,   // k=30: cos(337.5°) ≈ 0.924
    0.980785    // k=31: cos(348.75°) ≈ 0.981
};

const float sin_32_2[] = {
    0.000000,   // n=0:  sin(0°) = 0
    0.382683,   // n=1:  sin(22.5°)
    0.707107,   // n=2:  sin(45°)
    0.923880,   // n=3:  sin(67.5°)
    1.000000,   // n=4:  sin(90°) = 1
    0.923880,   // n=5:  sin(112.5°)
    0.707107,   // n=6:  sin(135°)
    0.382683,   // n=7:  sin(157.5°)
    0.000000,   // n=8:  sin(180°) = 0
    -0.382683,  // n=9:  sin(202.5°)
    -0.707107,  // n=10: sin(225°)
    -0.923880,  // n=11: sin(247.5°)
    -1.000000,  // n=12: sin(270°) = -1
    -0.923880,  // n=13: sin(292.5°)
    -0.707107,  // n=14: sin(315°)
    -0.382683,  // n=15: sin(337.5°)
    -0.000000,  // n=16: sin(360°) = 0
    0.382683,   // n=17: sin(382.5°) = sin(22.5°)
    0.707107,   // n=18: ...
    0.923880,
    1.000000,
    0.923880,
    0.707107,
    0.382683,
    0.000000,
    -0.382683,
    -0.707107,
    -0.923880,
    -1.000000,
    -0.923880,
    -0.707107,
    -0.382683
};

const float cos_32_2[] = {
	1.000000,   // k=0:  cos(0°) = 1
	0.923880,   // k=1:  cos(22.5°) ≈ 0.924
	0.707107,   // k=2:  cos(45°) ≈ 0.707
	0.382683,   // k=3:  cos(67.5°) ≈ 0.383
	0.000000,   // k=4:  cos(90°) = 0
	-0.382683,  // k=5: cos(112.5°) ≈ -0.383
	-0.707107,  // k=6: cos(135°) ≈ -0.707
	-0.923880,  // k=7: cos(157.5°) ≈ -0.924
	-1.000000,  // k=8: cos(180°) = -1
	-0.923880,  // k=9: cos(202.5°) ≈ -0.924
	-0.707107,  // k=10: cos(225°) ≈ -0.707
	-0.382683,  // k=11: cos(247.5°) ≈ -0.383
	-0.000000,  // k=12: cos(270°) = 0
	0.382683,   // k=13: cos(292.5°) ≈ 0.383
	0.707107,   // k=14: cos(315°) ≈ 0.707
	0.923880,   // k=15: cos(337.5°) ≈ 0.924
	1.000000,   // k=16:  cos(0°) = 1
	0.923880,   // k=17:  cos(22.5°) ≈ 0.924
	0.707107,   // k=18:  cos(45°) ≈ 0.707
	0.382683,   // k=19:  cos(67.5°) ≈ 0.383
	0.000000,   // k=20:  cos(90°) = 0
	-0.382683,  // k=21: cos(112.5°) ≈ -0.383
	-0.707107,  // k=22: cos(135°) ≈ -0.707
	-0.923880,  // k=23: cos(157.5°) ≈ -0.924
	-1.000000,  // k=24: cos(180°) = -1
	-0.923880,  // k=25: cos(202.5°) ≈ -0.924
	-0.707107,  // k=26: cos(225°) ≈ -0.707
	-0.382683,  // k=27: cos(247.5°) ≈ -0.383
	-0.000000,  // k=28: cos(270°) = 0
	0.382683,   // k=29: cos(292.5°) ≈ 0.383
	0.707107,   // k=30: cos(315°) ≈ 0.707
	0.923880   // k=31: cos(337.5°) ≈ 0.924
};

void HFI_Init(void)
{
	HFI_p.is_sample_n = 0;
	HFI_p.k = 0;
	HFI_p.prev_sample = 0.0f;
	HFI_p.HFI_ready = 0;
	HFI_p.buffer[0] = 0.0f;
	HFI_p.fre = 1750;  //此处注入频率和PWM存在耦合关系，32点注入，每两个PWM周期过一个点，共计64个PWM周期一个循环
	HFI_p.V_alpha = 0.0f;
	HFI_p.V_beta = 0.0f;
	HFI_p.angle = 0.0f;
	HFI_p.start_sample = 18;   //采样点数
	HFI_p.sample_cnt = 0;
	HFI_p.flip_cnt = 0;
	HFI_p.is_rotor_dirction_done = 0;
}

void HFI_process(float ialpha,float ibeta)  //旋转注入，电流环中断中运行
{
	if(HFI_p.is_sample_n)  //正半周
	{
		float sample_now = cos_32_1[HFI_p.k * HFI_TAB] * ialpha + sin_32_1[HFI_p.k * HFI_TAB] * ibeta;

		float di = sample_now - HFI_p.prev_sample;
		if(di > 0.01f)     //转换为电感倒数
		{
			HFI_p.buffer[HFI_p.k] = HFI_p.fre * di * ONE_BY_HFI_VOLTAGE;
		}

		HFI_p.k ++;
		if(HFI_p.k == HFI_SAMPLE_POINT)
		{
			HFI_p.k = 0;
			HFI_p.HFI_ready = HFI_TRUE;
		}
		HFI_p.V_alpha = HFI_VOLTAGE * cos_32_1[HFI_p.k * HFI_TAB];
		HFI_p.V_beta = HFI_VOLTAGE * sin_32_1[HFI_p.k * HFI_TAB];
	}
	else   //负半周
	{
		HFI_p.prev_sample = cos_32_1[HFI_p.k * HFI_TAB] * ialpha + sin_32_1[HFI_p.k * HFI_TAB] * ibeta;

		HFI_p.V_alpha = -HFI_VOLTAGE * cos_32_1[HFI_p.k * HFI_TAB];
		HFI_p.V_beta = -HFI_VOLTAGE * sin_32_1[HFI_p.k * HFI_TAB];

	}

	HFI_p.is_sample_n = !HFI_p.is_sample_n;
}

void fft32_bin2(float *real_in, float *real, float *imag)
{
	*real = 0.0f;
	*imag = 0.0f;

	for(int i = 0; i < 32; i++)
	{
		*real += real_in[i] * cos_32_2[i];
		*imag -= real_in[i] * sin_32_2[i];
	}

	*real *= 0.0315f;    //归一化
	*imag *= 0.0315f;
}

void fft16_bin2(float *real_in, float *real, float *imag) {
    *real = 0.0;
    *imag = 0.0;
    for (int i = 0; i < 16; i++) {
        // 复用32点的表，每隔2个取一个
        *real += real_in[i] * cos_32_2[2 * i];
        *imag -= real_in[i] * sin_32_2[2 * i];
    }
    *real *= 0.0625f;
    *imag *= 0.0625f;
}

void fft8_bin2(float *real_in, float *real, float *imag) {
    *real = 0.0;
    *imag = 0.0;
    for (int i = 0; i < 8; i++) {
        // 复用32点的表，每隔2个取一个
        *real += real_in[i] * cos_32_2[4 * i];
        *imag -= real_in[i] * sin_32_2[4 * i];
    }
    *real *= 0.125f;
    *imag *= 0.125f;
}

void fft32_bin1(float *real_in, float *real, float *imag)
{
	*real = 0.0f;
	*imag = 0.0f;

	for(int i = 0; i < 32; i++)
	{
		*real += real_in[i] * cos_32_1[i];
		*imag -= real_in[i] * sin_32_1[i];
	}

	*real *= 0.0315f;
	*imag *= 0.0315f;
}

void fft16_bin1(float *real_in, float *real, float *imag)
{
	*real = 0.0f;
	*imag = 0.0f;

	for(int i = 0; i < 16; i++)
	{
		*real += real_in[i] * cos_32_1[2 * i];
		*imag -= real_in[i] * sin_32_1[2 * i];
	}

	*real *= 0.0625f;
	*imag *= 0.0625f;
}

void fft8_bin1(float *real_in, float *real, float *imag) {
    *real = 0.0;
    *imag = 0.0;
    for (int i = 0; i < 8; i++) {
        // 复用32点的表，每隔2个取一个
        *real += real_in[i] * cos_32_1[4 * i];
        *imag -= real_in[i] * sin_32_1[4 * i];
    }
    *real *= 0.125f;
    *imag *= 0.125f;
}

void HFI_update(void)
{
	if(HFI_p.HFI_ready)
	{
//		HAL_GPIO_WritePin(RST__GPIO_Port, RST__Pin,GPIO_PIN_SET);
		HFI_p.HFI_ready = HFI_FALSE;
		float real_bin1, imag_bin1, real_bin2, imag_bin2;
		fft8_bin2(HFI_p.buffer, &real_bin2, &imag_bin2);
		float angle_bin_2 = - atan2(imag_bin2, real_bin2) *0.5f;
		//转子极性辨识，放于启动之前
		if(!HFI_p.is_rotor_dirction_done)
		{
			if(HFI_p.sample_cnt < HFI_p.start_sample)
			{
				HFI_p.sample_cnt ++;
				fft8_bin1(HFI_p.buffer, &real_bin1, &imag_bin1);
				float angle_bin_1 = -atan2(imag_bin1, real_bin1);

				if(fabsf(angdiff(angle_bin_2, angle_bin_1)) > HALF_PI)
				{
					HFI_p.flip_cnt ++;
				}
			}
			//TODO:角度矫正，是否加PLL，HFI+SMO融合
			else
			{
				if(HFI_p.flip_cnt >= (HFI_p.start_sample >> 1))
				{
					angle_bin_2 += pi;
					HFI_p.flip_cnt = 0;
				}
				HFI_p.angle = angle_bin_2;
				HFI_p.is_rotor_dirction_done = !HFI_p.is_rotor_dirction_done;
			}
		}
		else  //解算角度
		{
			if(fabsf(angdiff(angle_bin_2 + pi, HFI_p.angle)) <
					fabsf(angdiff(angle_bin_2, HFI_p.angle)))
			{
				angle_bin_2 += pi;
			}
			HFI_p.angle = angle_bin_2;  //更新angle值
			float error = angdiff(HFI_p.angle, HFI_PLL_p.angle);
			HFI_PLL(&HFI_PLL_p, error, 2.0f * (float)HFI_SAMPLE_POINT * Ts);  //32个点per周期，每个点正反注入
		}
		//TODO:连续性约束；初始转子位置辨识
//		HAL_GPIO_WritePin(RST__GPIO_Port, RST__Pin,GPIO_PIN_RESET);
	}
}

void HFI_PLL_Init(void)
{
	HFI_PLL_p.HFI_PLL_PI.Kp = 200.0f;
	HFI_PLL_p.HFI_PLL_PI.Ki = 5000.0f;
	HFI_PLL_p.HFI_PLL_PI.Integral = 0.0f;
	HFI_PLL_p.HFI_PLL_PI.UpLimitOutput = 1000.0f;
	HFI_PLL_p.HFI_PLL_PI.DownLimitOutput = -1000.0f;
	HFI_PLL_p.StopFre = 0.005f;
	HFI_PLL_p.angle = 0.0f;
	HFI_PLL_p.omega = 0.0f;
}

void HFI_PLL(HFI_PLL_s* PLL_p, float error, float dt)
{


	float PI_out = PI_Controller(error, &PLL_p->HFI_PLL_PI, dt);  //TODO:PLL省去atan2，或使用其他方法获取角度，得到可用稳定速度进行低速闭环。查询切换策略

	PLL_p->angle += PI_out * dt;

	PLL_p->angle = wrap_0_2pi(PLL_p->angle);

	PLL_p->omega = PLL_p->StopFre * PI_out + (1.0f - PLL_p->StopFre) * PLL_p->omega;

}

void HD_Init(void)
{
//	float Q = 5.0f;  //建议3-5
	float w0 = 0.392699f;  //中心频率：2.0f * pi / SAMPLE;
	float alpha = 0.0382683f;   //sinf(w0) / (2.0f * Q);
	float a0 = 1.0f + alpha;

	HD_p.BPF_p.b0 = alpha / a0;
	HD_p.BPF_p.b1 = 0.0f;
	HD_p.BPF_p.b2 = -alpha / a0;
	HD_p.BPF_p.a1 = -2.0f * cosf(w0) / a0;
	HD_p.BPF_p.a2 = (1.0f - alpha) / a0;
	HD_p.BPF_p.z1 = 0.0f;
	HD_p.BPF_p.z2 = 0.0f;
	HD_p.Im = 0.0f;
	HD_p.Re = 0.0f;
	HD_p.alpha = 0.025f;  //LPF
	HD_p.error = 0.0f;
	HD_p.k = 0;

	HD_p.HFI_PLL_p.HFI_PLL_PI.Kp = 100.0f;  //100  200
	HD_p.HFI_PLL_p.HFI_PLL_PI.Ki = 1000.0f; //1200  2200
	HD_p.HFI_PLL_p.HFI_PLL_PI.Integral = 0.0f;
	HD_p.HFI_PLL_p.HFI_PLL_PI.UpLimitOutput = 20000.0f;
	HD_p.HFI_PLL_p.HFI_PLL_PI.DownLimitOutput = -20000.0f;
	HD_p.HFI_PLL_p.StopFre = 0.001f;
	HD_p.HFI_PLL_p.angle = 0.0f;
	HD_p.HFI_PLL_p.omega = 0.0f;
}
float BPF(BPF_t* BPF, float x)
{
	float y = BPF->b0 * x + BPF->z1;
	BPF->z1 = BPF->b1 * x - BPF->a1 * y + BPF->z2;
	BPF->z2 = BPF->b2 * x - BPF->a2 * y;
	return y;
}

void HFI_HD_Update(float Ialpha, float Ibeta, float dt)
{

//	Ialpha = BPF(&HD_p.BPF_p, Ialpha);
//	Ibeta = BPF(&HD_p.BPF_p, Ibeta);
	//https://zhuanlan.zhihu.com/p/2064408504417498433
	float Re = cos_32_1[HD_p.k * HFI_TAB] * Ialpha - sin_32_1[HD_p.k * HFI_TAB] * Ibeta;
	float Im = sin_32_1[HD_p.k * HFI_TAB] * Ialpha + cos_32_1[HD_p.k * HFI_TAB] * Ibeta;

	HD_p.k ++;
	if(HD_p.k == HFI_SAMPLE_POINT)
	{
		HD_p.k = 0;
	}
	HD_p.Valpha = HFI_VOLTAGE * cos_32_1[HD_p.k * HFI_TAB];
	HD_p.Vbeta = HFI_VOLTAGE * sin_32_1[HD_p.k * HFI_TAB];

	Re = Re + HD_p.alpha * (HD_p.Re - Re);  //One-Order Filter
	Im = Im + HD_p.alpha * (HD_p.Im - Im);

	HD_p.Re = Re;
	HD_p.Im = Im;

	float theta2 = 2.0f * HD_p.HFI_PLL_p.angle;

	theta2 = wrap_0_2pi(theta2);

	float error = cosf(theta2) * Re + sinf(theta2) * Im;
	HD_p.error = error;
	HFI_PLL(&HD_p.HFI_PLL_p, error, dt);
	//TODO：添加进电流闭环中，测算运算时间；转子连续性或初始极性辨识
}

void SW_Init(void)
{
	SW_p.Is_Positive = 0;
	SW_p.PLL.HFI_PLL_PI.Kp = 60.0f;
	SW_p.PLL.HFI_PLL_PI.Ki = 50.0f;
	SW_p.PLL.HFI_PLL_PI.Integral = 0.0f;
	SW_p.PLL.HFI_PLL_PI.UpLimitOutput = 10000.0f;
	SW_p.PLL.HFI_PLL_PI.DownLimitOutput = -10000.0f;
	SW_p.PLL.angle = 0.0f;
	SW_p.PLL.omega = 0.0f;
	SW_p.PLL.StopFre = 0.001f;
	SW_p.Vd = 0.0f;
	SW_p.Ialpha = 0.0f;
	SW_p.Ibeta = 0.0f;
	SW_p.Iq = 0.0f;
}

void Square_Wave_Injection(float dt)
{
	float error = 0.0f;
	float theta = 0.0f;
	float s = sinf(SW_p.PLL.angle);
	float c = cosf(SW_p.PLL.angle);
	if(SW_p.Is_Positive)  //正半周
	{
		SW_p.Valpha = HFI_VOLTAGE * c;
		SW_p.Vbeta = HFI_VOLTAGE * s;

		error = (SW_p.Ibeta - FOC_param.I.beta) * c -(SW_p.Ialpha - FOC_param.I.alpha) * s;
		theta = atan2(FOC_param.I.beta - SW_p.Ibeta, FOC_param.I.alpha - SW_p.Ialpha);

	}
	else if(!SW_p.Is_Positive)
	{
		SW_p.Valpha = -HFI_VOLTAGE * c;
		SW_p.Vbeta = -HFI_VOLTAGE * s;

		error = (FOC_param.I.beta - SW_p.Ibeta) * c -(FOC_param.I.alpha - SW_p.Ialpha) * s;
		theta = atan2(SW_p.Ibeta - FOC_param.I.beta, SW_p.Ialpha - FOC_param.I.alpha);
	}
	SW_p.Ialpha = FOC_param.I.alpha;
	SW_p.Ibeta = FOC_param.I.beta;
	SW_p.theta = theta;
	//TODO:检查error符号构建误差以及解算，alpha轴，beta轴解算的影响
	SW_p.Is_Positive = !SW_p.Is_Positive;
//	error = - error;
	SW_p.error = error;
	HFI_PLL(&SW_p.PLL, error, dt);
}


