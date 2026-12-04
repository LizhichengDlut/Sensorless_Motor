/*
 * foc_math.c
 *
 *  Created on: 2026年10月26日
 *      Author: fan9ya
 */

#include "foc_math.h"

float angdiff(float anglea, float angleb)
{
	float dtheta = anglea - angleb;
	if(dtheta > pi)
	{
		dtheta -= TWO_PI;
	}
	else if(dtheta <= -pi)
	{
		dtheta += TWO_PI;
	}
	return dtheta;
}

float angle_interp_shortest(float theta1, float theta2, float alpha)
{
	float delta = angdiff(theta2, theta1);
	float theta_out = theta1 + alpha * delta;
	return wrap_0_2pi(theta_out);
}

