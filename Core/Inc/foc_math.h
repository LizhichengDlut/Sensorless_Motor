/*
 * foc_math.h
 *
 *  Created on: 2026年10月26日
 *      Author: fan9ya
 */

#ifndef INC_FOC_MATH_H_
#define INC_FOC_MATH_H_
#include "main.h"
#ifndef pi
#define pi 3.1415927
#endif
#ifndef TWO_PI
#define TWO_PI 2 * pi
#endif
float angdiff(float anglea, float angleb);   //返回两个角度的误差，避免越过2pi时误差突变;
float angle_interp_shortest(float theta1, float theta2, float alpha); //平滑过渡最短路径



#endif /* INC_FOC_MATH_H_ */
