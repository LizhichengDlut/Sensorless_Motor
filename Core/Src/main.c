/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "math.h"
#include "foc_math.h"
#include "comm.h"
#include "common_fuc.h"
#include "hfi.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static int16_t ia_offset,ic_offset;
float i_q_set = 0.0f, i_d_set = 0.0f;
float Speed_target = 0.0f;
//TODO：HFI与SMO速度融合，外差法试验以及转子位置初始辨识；转子初始辨识未完成时禁止旋转，防止反转


float Ts = 0.0f;
uint32_t fpwm = 0;
float theta_e = 0.0f, omega_e = 0.0f;

PI_Struct Id_PI_struct, Iq_PI_struct, Speed_PI_struct;

FOC_s FOC_param;

SMO_s SMO_param;

PLL_s PLL_param;

OPENLOOP_s OPENLOOP_param;

HFiToSMO_s HTS_param;

enum
{
	IDLE = 0,
	ALIGNMENT,
	POSITIVE_INJECT,
	POSITIVE_READ,
	NEGITIVE_INJECT,
	NEGITIVE_READ,

	RAMP,
	STABLIZED,
	CLOSELOOP,
	STOP
}Motor_S;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */
void PID_Init(void);
void SMO_Init(void);
void FOC_Init(void);
void PLL_Init(void);
void ADC_Init(void);
void OPENLOOP_Init(void);
void HTS_Init(void);
void calculate_offset(void);
void FOC_Loop(float dt);

E_struct SMO(float Ualpha,float Ubeta, float Ialpha, float Ibeta, float dt);

void PLL(E_struct *E, float dt);
void Get_dt(void);
void Dynamic_Set_Param(void);
void SendDataInISR(void);
void OpenLoop(void);
void From_HFI_To_SMO(void);
//TODO List Alignment->Ramp->Stablized
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_USART2_UART_Init();

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  uint16_t ring_rd_ptr = 0;
  const uint32_t tail_bit = 0x7f800000;

  Get_dt();   //获取频率和单步运行时间
  ADC_Init();
  PLL_Init();
  FOC_Init();
  SMO_Init();
  PID_Init();
  HFI_Init();
  HFI_PLL_Init();
  HD_Init();
  SW_Init();
  OPENLOOP_Init();
  HTS_Init();
  UART_RX_Init();


  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

  HAL_ADCEx_InjectedStart_IT(&hadc1);    //开启ADC注入中断
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

#ifdef HFI_ENABLE
//	  HFI_update();  //检查HFI更新
#endif



	  if(ring_rd_ptr != ring_wr_ptr)
	  {
		  VofaFrame_t *p = &ring_buf[ring_rd_ptr];
		  while(huart2.gState == HAL_UART_STATE_READY)
		  {
			  float tx_buf[8] = {p->ia_act, p->ia_est,p->ib_act,p->ib_est,p->open_theta,p->pll_theta,p->smo_omega};
			  memcpy(&tx_buf[7], &tail_bit, 4);
			  HAL_UART_Transmit_DMA(&huart2, (uint8_t *)tx_buf, 8 * 4);
		  }

  //TODO:MTPA Control, High up contorl frq, MTPA methods
		  ring_rd_ptr ++;
		  if(ring_rd_ptr >= RING_BUF_LEN) ring_rd_ptr = 0;
	  }
	  if(rx_flag == 1)
	  {
		  if(rx_byte == 0x05)
		  {
			 if(Motor_S == IDLE)
			 Motor_S = ALIGNMENT;
		  }
		  else if(rx_byte == 0x06)
		  {
			  Motor_S = STOP;
		  }
		  else if(rx_byte == 0x09)
		  {
			  i_d_set += 0.1f;
		  }
		  else if(rx_byte == 0x10)
		  {
			  i_d_set -= 0.1f;
		  }
		  else if(rx_byte == 0x11)
		  {
			  Speed_target += 500.0f;
		  }
		  else if(rx_byte == 0x12)
		  {
			  Speed_target -= 500.0f;
		  }

		  rx_flag = 0;
	  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* ADC_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(ADC_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC_IRQn);
}

/* USER CODE BEGIN 4 */
void ADC_Init(void)
{


	HAL_ADCEx_InjectedStart(&hadc1);
	HAL_ADCEx_InjectedStart(&hadc2);
	HAL_Delay(100);
	calculate_offset();
}

void calculate_offset(void)
	{
	    uint16_t count = 1000;

	    uint32_t ia_offset_sum = 0, ic_offset_sum = 0;

	    for (uint16_t i = 0; i < count; i++)
	    {
	    	uint16_t ia_adc = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1); // ia
	        uint16_t ic_adc = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1); // ic
	        ia_offset_sum += ia_adc;
	        ic_offset_sum += ic_adc;
	    }
//	    ia_offset = ia_offset_sum / count;
//	    ic_offset = ic_offset_sum / count;
	    ia_offset = 2070;
	    ic_offset = 2070;
	}

void PID_Init(void)
{
	Id_PI_struct.Kp = 8.0f ;   //Kp = L * omega_c  6.6
	Id_PI_struct.Ki = 700.0f;     //Ki = R * omega_c, omega_c一般取开关频率的1/10 ~ 1/20;此处为1000Hz  3299
	Id_PI_struct.Integral = 0.0f;
	Id_PI_struct.DownLimitOutput = -300.0f;
	Id_PI_struct.UpLimitOutput = 300.0f;

	Iq_PI_struct.Kp = 8.0f ;    //TRY:13.19
	Iq_PI_struct.Ki = 700.0f;    //TRY 3200
	Iq_PI_struct.Integral = 0.0f;
	Iq_PI_struct.DownLimitOutput = -300.0f;
	Iq_PI_struct.UpLimitOutput = 300.0f;


	Speed_PI_struct.Kp = 0.05f;
	Speed_PI_struct.Ki = 10.0f;
	Speed_PI_struct.Integral = 0.0f;
	Speed_PI_struct.DownLimitOutput = -30.0f;
	Speed_PI_struct.UpLimitOutput = 30.0f;

}

void SMO_Init(void)
{
	Motor_S = IDLE;
	SMO_param.E_em.E_alpha = 0.0f;
	SMO_param.E_em.E_beta = 0.0f;
	SMO_param.Stop_Fre = SMO_FRE_MIN;   //滤波器参数为5倍电频率 5 * omega_e/2pi / fpwm, omega_e为电频率

	SMO_param.Zeta.E_alpha = 0.0f;
	SMO_param.Zeta.E_beta = 0.0f;

	SMO_param.theta = 0.0f;
	SMO_param.theta_pre = 0.0f;
	SMO_param.K_speed = 210.0f;   //由rad/s转化为rpm
	SMO_param.omega = 0.0f;
	SMO_param.f_speed = 0.1f;     //速度滤波
	SMO_param.CNT_MAX = 100;
	SMO_param.d_theta_cnt = 0;
	SMO_param.omega_ave = 0.0f;
	SMO_param.f_second_speed = 0.0005f;  //速度第二次滤波
	SMO_param.omega_sec = 0.0f;
	SMO_param.E_hat_filter.E_alpha = 0.0f;
	SMO_param.E_hat_filter.E_beta = 0.0f;
	SMO_param.f_e_filter = 0.006f;       //反电动势滤波截止频率


	SMO_param.hat_i_alpha = 0.0f;
	SMO_param.hat_i_beta = 0.0f;
	SMO_param.hat_omega_e = 0.0f;
	SMO_param.sat_param.a = 50.0f;
	SMO_param.sat_param.k = SMO_K_MIN ;  //k = 2 * omega_e/2pi * flux * a ;滑膜增益为反电动势峰值的2倍
}

void FOC_Init(void)
{

	FOC_param.I.alpha = 0.0f;
	FOC_param.I.beta = 0.0f;
	FOC_param.U.alpha = 0.0f;
	FOC_param.U.beta = 0.0f;
	FOC_param.Ud = 0.0f;
	FOC_param.Uq = 0.0f;
	FOC_param.Iq = 0.0f;
	FOC_param.Id = 0.0f;
	FOC_param.ia = 0.0f;
	FOC_param.ib = 0.0f;
	FOC_param.ic = 0.0f;
}

void PLL_Init(void)
{
	PLL_param.Angle_Omega.omega_hat = 0.0f;
	PLL_param.Angle_Omega.theat_hat = 0.0f;
	PLL_param.PLL_PI.DownLimitOutput = -10000.0f;
	PLL_param.PLL_PI.UpLimitOutput = 10000.0f;
	PLL_param.PLL_PI.Integral = 0.0f;
	PLL_param.PLL_PI.Ki = 325000.0f;   //Ki = omega_n^2 / k2  ,omega_n为锁相环自然角频率，k2 = omega_e * flux
	PLL_param.PLL_PI.Kp = 1131.0f;    //Kp = 2 * \epsilon * omega_n /k2  \epsilon为阻尼系数，设为1或更大
	PLL_param.Stop_Fre = 0.001f;   //omega_e LPF滤波器  * omega_e /2pi /fpwm
	PLL_param.E_mag_max = 0.0f;
}

void OPENLOOP_Init(void)
{

	OPENLOOP_param.CNT = 0;
	OPENLOOP_param.CNT_MAX = 1000;       //250ms
	OPENLOOP_param.I_d_Aligment = 0.0f;
	OPENLOOP_param.I_q_Aligment = 0.0f;
	OPENLOOP_param.acc = 200.0f;
	OPENLOOP_param.alpha = 0.0f;
	OPENLOOP_param.i_q_Ramp = 3.6f;//3.6f
	OPENLOOP_param.I_q_CloseLoop = 0.6f;
	OPENLOOP_param.omega_e_limit = 200.0f;
	OPENLOOP_param.omega = 0.0f;
	OPENLOOP_param.theta = 0.0f;
	OPENLOOP_param.I_q_STABLIZED = 1.0f;
	OPENLOOP_param.T_stablized = 1000.0f;   //50us per calcaulate, 1000time for 50ms
	OPENLOOP_param.SpeedCNT = 0;
	OPENLOOP_param.SpeedCNTMAX = 500;
}

void FOC_Loop(float dt)
{

		float s = sinf(theta_e);
		float c = cosf(theta_e);

		int16_t ic_adc = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);

		int16_t ia_adc = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
		float ia_raw = (float)(ia_adc - ia_offset) * -CURRENT_GAIN;
		float ic_raw = (float)(ic_adc - ic_offset) * CURRENT_GAIN ;

		//One-Order Digital Filter
		FOC_param.ia = ia_raw * CURRENT_FILTER_ALPHA + (1 - CURRENT_FILTER_ALPHA) * FOC_param.ia;
		FOC_param.ic = ic_raw * CURRENT_FILTER_ALPHA + (1 - CURRENT_FILTER_ALPHA) * FOC_param.ic;

		FOC_param.ib = -(FOC_param.ia + FOC_param.ic);

		//Clerk Convert
		FOC_param.I.alpha = FOC_param.ia;
		FOC_param.I.beta = (-FOC_param.ia - FOC_param.ic - FOC_param.ic) * OneDivSqrt3;

		//Park Convert
		FOC_param.Id = FOC_param.I.alpha * c + FOC_param.I.beta * s;
		FOC_param.Iq = - FOC_param.I.alpha * s + FOC_param.I.beta * c;


		//FeedForward
//		float u_d_feedforward = 0.0f;
//		float u_q_feedforward =  flux * omega_e;

		//Current Error
		float i_d_error = i_d_set - FOC_param.Id;
		float i_q_error = i_q_set - FOC_param.Iq;

		//PI Controller
		FOC_param.Ud = PI_Controller(i_d_error, &Id_PI_struct, dt);
		FOC_param.Uq = PI_Controller(i_q_error, &Iq_PI_struct, dt);

		if(Motor_S == POSITIVE_INJECT)
		{
			FOC_param.Ud = HFI_VOLTAGE;
			FOC_param.Uq = 0.0f;
		}
		else if(Motor_S == NEGITIVE_INJECT)
		{
			FOC_param.Ud = -HFI_VOLTAGE;
			FOC_param.Uq = 0.0f;
		}



		float vmax = Udc * OneDivSqrt3;
		limit_volt(&FOC_param.Ud, &FOC_param.Uq, vmax);  //圆限幅

		//Anti-Park
		FOC_param.U.alpha = FOC_param.Ud * c - FOC_param.Uq * s;
		FOC_param.U.beta = FOC_param.Ud * s + FOC_param.Uq * c;

#ifdef HFI_ENABLE
//		HFI_process(FOC_param.I.alpha, FOC_param.I.beta);
//		if(!HFI_p.is_rotor_dirction_done)
//		{
//			FOC_param.U.alpha = HFI_p.V_alpha;
//			FOC_param.U.beta = HFI_p.V_beta;
//		}
//		else
//		{
//			FOC_param.U.alpha += HFI_p.V_alpha;
//			FOC_param.U.beta += HFI_p.V_beta;
//		}

		if(Motor_S == ALIGNMENT || Motor_S == RAMP || Motor_S == STABLIZED)
		{
			HFI_HD_Update(FOC_param.I.alpha, FOC_param.I.beta, dt);
			FOC_param.U.alpha += HD_p.Valpha;
			FOC_param.U.beta += HD_p.Vbeta;
//			Square_Wave_Injection(dt);
//			FOC_param.U.alpha += SW_p.Valpha;
//			FOC_param.U.beta += SW_p.Vbeta;
//			FOC_param.Uq = 0.0f;
		}

#endif

		//SVPWM
		SVPWM(FOC_param.U.alpha,FOC_param.U.beta);

}




E_struct SMO(float Ualpha,float Ubeta, float Ialpha, float Ibeta, float dt)
{
	E_struct E_hat;
	float hat_i_alpha = SMO_param.hat_i_alpha;
	float hat_i_beta = SMO_param.hat_i_beta;

	float s1 = hat_i_alpha - Ialpha;
	float s2 = hat_i_beta - Ibeta;

	SMO_param.Zeta.E_alpha = sat(s1);
	SMO_param.Zeta.E_beta = sat(s2);

	float hat_i_alpha_n = hat_i_alpha - dt * R_div_Ld * hat_i_alpha + dt * Div_Ld * (Ualpha - SMO_param.Zeta.E_alpha - SMO_param.E_em.E_alpha);
	float hat_i_beta_n = hat_i_beta - dt * R_div_Ld * hat_i_beta + dt * Div_Ld * (Ubeta - SMO_param.Zeta.E_beta - SMO_param.E_em.E_beta);


#ifdef Ld_Lq_Div_Ld
	hat_i_alpha_n = hat_i_alpha_n - dt * Ld_Lq_Div_Ld * hat_i_beta * SMO_param.hat_omega_e;
	hat_i_beta_n = hat_i_beta_n + dt * Ld_Lq_Div_Ld * hat_i_alpha * SMO_param.hat_omega_e;
#endif


	SMO_param.hat_i_alpha = hat_i_alpha_n;
	SMO_param.hat_i_beta = hat_i_beta_n;

	//一阶低通滤波
	E_hat.E_alpha = SMO_param.E_em.E_alpha + TWO_PI * SMO_param.Stop_Fre * (SMO_param.Zeta.E_alpha - SMO_param.E_em.E_alpha);
	E_hat.E_beta = SMO_param.E_em.E_beta + TWO_PI * SMO_param.Stop_Fre * (SMO_param.Zeta.E_beta - SMO_param.E_em.E_beta);

	SMO_param.E_em.E_alpha = E_hat.E_alpha;
	SMO_param.E_em.E_beta = E_hat.E_beta;
//
//	//使用反正切时，将Ealpha，Ebeta再进行滤波
//
//	SMO_param.E_hat_filter.E_alpha = SMO_param.E_hat_filter.E_alpha + TWO_PI * SMO_param.f_e_filter * (E_hat.E_alpha - SMO_param.E_hat_filter.E_alpha);
//	SMO_param.E_hat_filter.E_beta = SMO_param.E_hat_filter.E_beta + TWO_PI * SMO_param.f_e_filter * (E_hat.E_beta - SMO_param.E_hat_filter.E_beta);

//	SMO_param.theta = atan2(-SMO_param.E_hat_filter.E_alpha,SMO_param.E_hat_filter.E_beta);
//	SMO_param.theta = atan2(-SMO_param.Zeta.E_alpha,SMO_param.Zeta.E_beta);
//	float theta_mux = fabsf(angdiff(SMO_param.theta, SMO_param.theta_pre));   //电机不可能倒转
//	if(SMO_param.d_theta_cnt < SMO_param.CNT_MAX)  //分频
//	{
//		SMO_param.omega_ave += theta_mux;
//		SMO_param.d_theta_cnt ++;
//	}
//	else
//	{
//		SMO_param.omega = (1 - SMO_param.f_speed) * SMO_param.omega + SMO_param.f_speed * SMO_param.omega_ave * SMO_param.K_speed;
//		SMO_param.d_theta_cnt = 0;
//		SMO_param.omega_ave = 0.0f;
//		if(Motor_S == CLOSELOOP)
//		{
//			float error_vel = Speed_target - SMO_param.omega;
//			i_q_set = PI_Controller(error_vel, &Speed_PI_struct, Ts);
//		}
//
//	}
//	SMO_param.omega_sec = (1 - SMO_param.f_second_speed) * SMO_param.omega_sec + SMO_param.f_second_speed * SMO_param.omega;  //二次滤波
//
//	SMO_param.theta_pre = SMO_param.theta;
//
//	if(SMO_param.theta < 0)
//	{
//		SMO_param.theta += TWO_PI;
//	}
//	SMO_param.theta -= HALF_PI;   //补偿相位超前
//	while(SMO_param.theta >= TWO_PI) SMO_param.theta -= TWO_PI;
//	while(SMO_param.theta < 0.0f) SMO_param.theta += TWO_PI;
	return E_hat;
}





void PLL(E_struct *E, float dt)
{
	float E_mag = sqrtf(E->E_alpha * E->E_alpha + E->E_beta * E->E_beta);

	E_mag = (E_mag > E_MIN) ? E_mag : E_MIN;  //防止除0

//	TODO:PLL公式核对

	float PI_in = (-E->E_alpha * cosf(PLL_param.Angle_Omega.theat_hat) - E->E_beta * sinf(PLL_param.Angle_Omega.theat_hat)) / E_mag;//归一化输入

	float PI_out = PI_Controller(PI_in, &PLL_param.PLL_PI, dt);

	float theta = PLL_param.Angle_Omega.theat_hat + PI_out * dt; //前向欧拉法积分器
	while(theta >= TWO_PI) theta -= TWO_PI;
	while(theta < 0) theta += TWO_PI;

	PLL_param.Angle_Omega.theat_hat = theta;
	//一阶低通滤波
	float omega = PLL_param.Angle_Omega.omega_hat + PLL_param.Stop_Fre * (PI_out - PLL_param.Angle_Omega.omega_hat);

	PLL_param.Angle_Omega.omega_hat = omega;

	if(E_mag > PLL_param.E_mag_max)   //更新最大值
		PLL_param.E_mag_max = E_mag;

	//相位补偿
}

void Get_dt(void)
{

	uint32_t Freq = HAL_RCC_GetPCLK2Freq();
	fpwm = Freq / ((TIM1->ARR + 1) * (TIM1->PSC + 1));   //此频率为中心对称PWM频率
	Ts = 1.0f / fpwm;

}


void OpenLoop(void)
{
/*
	switch(Motor_S)
			{
			case IDLE:
				break;
			case ALIGNMENT:
				i_d_set = OPENLOOP_param.I_d_Aligment;
				i_q_set = OPENLOOP_param.I_q_Aligment;

				OPENLOOP_param.theta = 0.0f;
				OPENLOOP_param.omega = 0.0f;
				OPENLOOP_param.CNT++;
				if(OPENLOOP_param.CNT > OPENLOOP_param.CNT_MAX) //50ms
				{
					OPENLOOP_param.CNT = 0;
					Motor_S = RAMP;
				}
				theta_e = OPENLOOP_param.theta;
				omega_e = OPENLOOP_param.omega;

				break;
			case RAMP:
				i_d_set = 0.0f;
#ifdef HFI_ENABLE
//				if(HFI_p.is_rotor_dirction_done)
				{
					theta_e = HD_p.HFI_PLL_p.angle;
					omega_e = HD_p.HFI_PLL_p.omega;
				}
#endif
//				i_d_set = 0.0f;
//				float i_q_ramp_dot = (OPENLOOP_param.i_q_Ramp - OPENLOOP_param.I_q_Aligment) * OPENLOOP_param.omega / OPENLOOP_param.omega_e_limit;
//				i_q_set = OPENLOOP_param.I_q_Aligment + i_q_ramp_dot; //q轴电流斜坡
//
//				OPENLOOP_param.omega = OPENLOOP_param.omega + (float)OPENLOOP_param.acc * Ts;
//				OPENLOOP_param.theta = OPENLOOP_param.theta + OPENLOOP_param.omega * Ts;
//				while(OPENLOOP_param.theta >= TWO_PI) OPENLOOP_param.theta -= TWO_PI;
//				while(OPENLOOP_param.theta < 0.0f) OPENLOOP_param.theta += TWO_PI;
//
//				if(OPENLOOP_param.omega > OPENLOOP_param.omega_e_limit)
//				{
//					OPENLOOP_param.omega = OPENLOOP_param.omega_e_limit;
//					Motor_S = STABLIZED;
//				}
//				theta_e = OPENLOOP_param.theta;
//				omega_e = OPENLOOP_param.omega;
				break;
			case STABLIZED:
				OPENLOOP_param.theta = OPENLOOP_param.theta + OPENLOOP_param.omega * Ts;
				while(OPENLOOP_param.theta >= TWO_PI) OPENLOOP_param.theta -= TWO_PI;
				while(OPENLOOP_param.theta < 0.0f) OPENLOOP_param.theta += TWO_PI;

				float i_q_per_sec = (OPENLOOP_param.i_q_Ramp - OPENLOOP_param.I_q_STABLIZED) / OPENLOOP_param.T_stablized;
				if(i_q_set > OPENLOOP_param.I_q_STABLIZED)
					i_q_set -= i_q_per_sec;   //斜坡减iq
				theta_e = OPENLOOP_param.theta;

				float OpenLoop_theta_lead = OPENLOOP_param.theta + 1.56f;  //补偿注意修改

				if(fabsf(angdiff(PLL_param.Angle_Omega.theat_hat, OpenLoop_theta_lead)) < 0.25f)
				{
					OPENLOOP_param.CNT++;
				}
				else
				{
					OPENLOOP_param.CNT = 0;
				}
				if(OPENLOOP_param.CNT > OPENLOOP_param.CNT_MAX)
				{
					OPENLOOP_param.CNT = 0;
					OPENLOOP_param.alpha = 0.0f;
					Motor_S = CLOSELOOP;
				}
				break;
			case CLOSELOOP:
//				i_d_set = 0.0f;  //弱磁
				//TODO:动态调整滑膜增益，LPF截止频率和PLL带宽
				if(OPENLOOP_param.alpha < 1.0f)
				{
					OPENLOOP_param.alpha += 1.0f / (float)OPENLOOP_param.CNT_MAX;
					float theta_pll_aligned = wrap_0_2pi(PLL_param.Angle_Omega.theat_hat - HALF_PI);
					float theta_pll = wrap_0_2pi(PLL_param.Angle_Omega.theat_hat);
					theta_e = angle_interp_shortest(theta_pll_aligned, theta_pll, OPENLOOP_param.alpha);
					i_q_set = (1 - OPENLOOP_param.alpha) * OPENLOOP_param.I_q_STABLIZED + OPENLOOP_param.alpha * OPENLOOP_param.I_q_CloseLoop;
				}
				else
				{
					theta_e = PLL_param.Angle_Omega.theat_hat;
					omega_e = PLL_param.Angle_Omega.omega_hat;
					theta_e = wrap_0_2pi(theta_e);
				}
				break;
			case STOP:				//慢慢减速，等到低于阈值之后清空积分和误差，重新初始化，关掉PWM输出
				i_q_set = 0;
				i_d_set = 0;
				OPENLOOP_param.alpha = 0;

				break;
			}
//		HAL_GPIO_WritePin(RST__GPIO_Port, RST__Pin,GPIO_PIN_SET);
			if(Motor_S != IDLE)
			{
				FOC_Loop(Ts);
				if(Motor_S != ALIGNMENT && Motor_S != STOP)
				{
					SMO(FOC_param.U.alpha, FOC_param.U.beta,FOC_param.I.alpha,FOC_param.I.beta,Ts);
					PLL(&SMO_param.E_em,Ts);
//					Dynamic_Set_Param();  //动态调整
				}
			}
//			if(Motor_S == CLOSELOOP || (Motor_S == RAMP && HFI_p.is_rotor_dirction_done))  //速度闭环
			if(Motor_S == CLOSELOOP || (Motor_S == RAMP ))  //速度闭环
			{
				if(OPENLOOP_param.SpeedCNT < OPENLOOP_param.SpeedCNTMAX)
					OPENLOOP_param.SpeedCNT ++;
				else
				{
					float error_vel = Speed_target - omega_e;
					i_q_set = PI_Controller(error_vel, &Speed_PI_struct, Ts);
					OPENLOOP_param.SpeedCNT = 0;
				}

			}
		SendDataInISR();
//		HAL_GPIO_WritePin(RST__GPIO_Port, RST__Pin, GPIO_PIN_RESET);
 *
 */
}

void HTS_Init(void)
{
	Motor_S = IDLE;
	HTS_param.INJECT_CNT = 0;
	HTS_param.INJECT_CNT_MAX = 40;
	HTS_param.READ_CNT_MAX = 500;
	HTS_param.ALIGNMENT_CNT = 0;
	HTS_param.ALIGNMENT_CNT_MAX = 3000;  //100ms
	HTS_param.CLOSELOOP_CNT = 0;
	HTS_param.CLOSELOOP_CNT_MAX = 3000;
	HTS_param.RAMP_CNT = 0;
	HTS_param.RAMP_CNT_MAX = 3000;
	HTS_param.STABLIZED_CNT = 0;
	HTS_param.STABLIZED_CNT_MAX = 3000;
	HTS_param.STOP_CNT = 0;
	HTS_param.STOP_CNT_MAX = 3000;
	HTS_param.SpeedCNT = 0;
	HTS_param.SpeedCNT_MAX = 500;
	HTS_param.alpha = 0.0f;
	HTS_param.speed = 0.0f;
	HTS_param.SpeedAcc = 5;
	HTS_param.IF_POSI = 0;
	HTS_param.Id_Inject_Ne_MAX = 0.0f;
	HTS_param.Id_Inject_Po_MAX = 0.0f;
}

void From_HFI_To_SMO(void)
{
	switch(Motor_S)
	{
	case IDLE:
		i_q_set = 0;
		i_d_set = 0;

		HTS_Init();  //跳转到IDLE
		HD_Init();		//清除所有积分
		SW_Init();
		FOC_Init();
		PID_Init();
		PLL_Init();
		SMO_Init();
		break;
	case ALIGNMENT:

		i_d_set = 0.0f;
		i_q_set = 0.0f;
		HTS_param.ALIGNMENT_CNT ++;
		if(HTS_param.ALIGNMENT_CNT == HTS_param.CLOSELOOP_CNT_MAX)
		{
			HTS_param.ALIGNMENT_CNT = 0;
			//转子极性辨识在此处完成
			Motor_S = POSITIVE_INJECT;
			Speed_target = 0.0f;
		}
		break;
	case POSITIVE_INJECT:
		theta_e = HD_p.HFI_PLL_p.angle;
//		theta_e = 0.0f;
		HTS_param.INJECT_CNT ++;
		if(HTS_param.INJECT_CNT == HTS_param.INJECT_CNT_MAX)
		{
			HTS_param.INJECT_CNT = 0;
			Motor_S = POSITIVE_READ;
		}
	case POSITIVE_READ:
		HTS_param.INJECT_CNT ++;
		float id_p_inject = fabsf(FOC_param.Id);
		if(id_p_inject > HTS_param.Id_Inject_Po_MAX)
			HTS_param.Id_Inject_Po_MAX = id_p_inject;
		if(HTS_param.INJECT_CNT == HTS_param.READ_CNT_MAX)
		{
			HTS_param.INJECT_CNT = 0;
			Motor_S = NEGITIVE_INJECT;
		}
	case NEGITIVE_INJECT:
		HTS_param.INJECT_CNT ++;
		if(HTS_param.INJECT_CNT == HTS_param.INJECT_CNT_MAX)
		{
			HTS_param.INJECT_CNT = 0;
			Motor_S = NEGITIVE_READ;
		}
	case NEGITIVE_READ:
		HTS_param.INJECT_CNT ++;
		float id_n_inject = fabsf(FOC_param.Id);
		if(id_n_inject > HTS_param.Id_Inject_Ne_MAX)
			HTS_param.Id_Inject_Ne_MAX = id_n_inject;
		if(HTS_param.INJECT_CNT == HTS_param.READ_CNT_MAX)
		{
			HTS_param.IF_POSI = (HTS_param.Id_Inject_Po_MAX > HTS_param.Id_Inject_Ne_MAX) ? 1: 0;
			HTS_param.INJECT_CNT = 0;
			Motor_S = RAMP;
		}
	case RAMP:
		theta_e = HTS_param.IF_POSI ? HD_p.HFI_PLL_p.angle : HD_p.HFI_PLL_p.angle + pi;  //探索脉振交叉耦合的补偿
//		theta_e += 0.7f;  //交叉补偿  TODO：补偿角度
		theta_e = wrap_0_2pi(theta_e);
//		theta_e = 0.0f;
		omega_e = HD_p.HFI_PLL_p.omega;
		if(HD_p.HFI_PLL_p.omega > 300.0f && PLL_param.Angle_Omega.omega_hat > 300.0f)
		{

			if(fabsf(angdiff(PLL_param.Angle_Omega.theat_hat, theta_e)) < 0.9f)
			{
				HTS_param.RAMP_CNT++;
			}
			else
			{
				HTS_param.RAMP_CNT = 0;
			}
			if(HTS_param.RAMP_CNT > HTS_param.RAMP_CNT_MAX)
			{
				HTS_param.RAMP_CNT = 0;
				Motor_S = STABLIZED;
			}
		}
		break;
	case STABLIZED:  //融合过程
		omega_e = HD_p.HFI_PLL_p.omega;

		if(HTS_param.alpha < 1.0f)
		{
			HTS_param.alpha += 1.0f / (float)HTS_param.STABLIZED_CNT_MAX;
			float theta_pll_aligned = HTS_param.IF_POSI ? HD_p.HFI_PLL_p.angle : HD_p.HFI_PLL_p.angle + pi;
//			theta_pll_aligned += 0.08f * FOC_param.Iq;  //交叉补偿
			theta_pll_aligned = wrap_0_2pi(theta_pll_aligned);
			float theta_pll = PLL_param.Angle_Omega.theat_hat;
			theta_e = angle_interp_shortest(theta_pll_aligned, theta_pll, HTS_param.alpha);
		}
		else
		{
			Motor_S = CLOSELOOP;
			HTS_param.alpha = 0.0f;
		}
		break;
	case CLOSELOOP:
		i_d_set = 0.0f;
		theta_e = PLL_param.Angle_Omega.theat_hat;
		omega_e = PLL_param.Angle_Omega.omega_hat;
		if(omega_e < 200.0f)
		{
			Motor_S = STOP;
		}
		break;
	case STOP:
		theta_e = PLL_param.Angle_Omega.theat_hat;
		omega_e = PLL_param.Angle_Omega.omega_hat;
		Speed_target = 0.0f;


		if(omega_e < 100.0f)
			HTS_param.STOP_CNT ++;
		if(HTS_param.STOP_CNT == HTS_param.STOP_CNT_MAX)
		{
			Motor_S = IDLE;
			HTS_param.STOP_CNT = 0;
		}
		break;
	}

	if(Motor_S != IDLE)
	{
		FOC_Loop(Ts);
		if(Motor_S == STABLIZED || Motor_S == RAMP)
		{
			if(HD_p.HFI_PLL_p.omega > 250.0f)
			{
				SMO(FOC_param.U.alpha, FOC_param.U.beta,FOC_param.I.alpha,FOC_param.I.beta,Ts);
				PLL(&SMO_param.E_em,Ts);
			}
		}
		if(Motor_S == CLOSELOOP || Motor_S == STOP)
		{
			SMO(FOC_param.U.alpha, FOC_param.U.beta,FOC_param.I.alpha,FOC_param.I.beta,Ts);
			PLL(&SMO_param.Zeta,Ts);
		}
		if(Motor_S == RAMP || Motor_S == STABLIZED || Motor_S == CLOSELOOP || Motor_S == STOP)  //速度闭环
		{
			if(HTS_param.SpeedCNT < HTS_param.SpeedCNT_MAX)
				HTS_param.SpeedCNT ++;
			else
			{
				if(Speed_target > HTS_param.speed)  //斜坡加减速
				{
					HTS_param.speed += (float)HTS_param.SpeedAcc;
				}
				else if(Speed_target < HTS_param.speed)
				{
					HTS_param.speed -= (float)HTS_param.SpeedAcc;
				}
				float error_vel = HTS_param.speed - omega_e;
				i_q_set = PI_Controller(error_vel, &Speed_PI_struct, Ts);
				HTS_param.SpeedCNT = 0;
			}

		}
	}
	SendDataInISR();
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	if(hadc->Instance == ADC1)
	{
//		OpenLoop();
		From_HFI_To_SMO();
	}
}

void Dynamic_Set_Param(void)
{
	float delta_theta = 0.0f;
//	TODO:更改为按阶段给不同的滤波值，
//	SMO_param.Stop_Fre = 2.0f * omega_e / TWO_PI * Ts;

//	float omega_filter = omega_e / (TWO_PI * fpwm);
//	if(omega_filter > 0.006f && omega_filter < 0.3f)
//	{
//				SMO_param.Stop_Fre = omega_filter;
//				SMO_param.f_e_filter = omega_filter;
//	}
//	if(omega_filter > 0.006f && omega_filter < 0.008f)
//	{
//		SMO_param.Stop_Fre = 0.007f;
//		SMO_param.f_e_filter = 0.007f;
//	}
//	if(omega_filter > 0.009f && omega_filter < 0.011f)
//	{
//		SMO_param.Stop_Fre = 0.01f;
//		SMO_param.f_e_filter = 0.01f;
//	}
//	if(omega_filter > 0.012f && omega_filter < 0.014f)
//	{
//		SMO_param.Stop_Fre = 0.013f;
//		SMO_param.f_e_filter = 0.013f;
//	}
//	if(omega_filter > 0.015f && omega_filter < 0.017f)
//	{
//		SMO_param.Stop_Fre = 0.016f;
//		SMO_param.f_e_filter = 0.016f;
//	}
//	if(omega_filter > 0.018f && omega_filter < 0.020f)
//	{
//		SMO_param.Stop_Fre = 0.019f;
//		SMO_param.f_e_filter = 0.019f;
//	}
//	if(omega_filter > 0.021f && omega_filter < 0.023f)
//	{
//		SMO_param.Stop_Fre = 0.022f;
//		SMO_param.f_e_filter = 0.022f;
//	}
//	if(omega_filter > 0.025f && omega_filter < 0.027f)
//	{
//		SMO_param.Stop_Fre = 0.026f;
//		SMO_param.f_e_filter = 0.026f;
//	}
//	if(omega_filter > 0.028f && omega_filter < 0.030f)
//	{
//		SMO_param.Stop_Fre = 0.029f;
//		SMO_param.f_e_filter = 0.029f;
//	}

	if(SMO_param.Stop_Fre > 0.4f)
		SMO_param.Stop_Fre = 0.4f;
	if(SMO_param.Stop_Fre < SMO_FRE_MIN)  //初始化值
	{
		SMO_param.Stop_Fre = SMO_FRE_MIN;
	}
	if(Motor_S == CLOSELOOP && OPENLOOP_param.alpha > 1.0f)
	{
		delta_theta = 1.5f;  //固定延迟0.4636;
		theta_e = theta_e + delta_theta;   //相位补偿
	}
	while(theta_e >= TWO_PI) theta_e -= TWO_PI;
	while(theta_e < 0 ) theta_e += TWO_PI;
	if(Motor_S == STABLIZED)
	{
		SMO_param.theta = SMO_param.theta + 0.45f;
		SMO_param.theta = wrap_0_2pi(SMO_param.theta);
	}



//	SMO_param.sat_param.k = 2 * PLL_param.E_mag_max * SMO_param.sat_param.a;   //2倍反电动势峰值
	if(SMO_param.sat_param.k < SMO_K_MIN )
		SMO_param.sat_param.k = SMO_K_MIN;
}

void SendDataInISR(void)
{
	ring_buf[ring_wr_ptr].ia_act = FOC_param.I.alpha;
	ring_buf[ring_wr_ptr].ia_est = FOC_param.Iq;
	ring_buf[ring_wr_ptr].ib_act = Speed_target;
	ring_buf[ring_wr_ptr].ib_est = HD_p.HFI_PLL_p.omega;
	ring_buf[ring_wr_ptr].open_theta = HD_p.HFI_PLL_p.angle;
	ring_buf[ring_wr_ptr].pll_theta = PLL_param.Angle_Omega.omega_hat;
	ring_buf[ring_wr_ptr].smo_omega = PLL_param.Angle_Omega.theat_hat;

	ring_wr_ptr ++;
	if(ring_wr_ptr >= RING_BUF_LEN) ring_wr_ptr = 0;

}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
