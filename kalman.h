/*
  File        : kalman.h
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.7 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Declarations of the Kalman filter used on the altitude.
*/
#ifndef _KALMAN_H
#define _KALMAN_H
// Kalman variables
extern float f_1;//=1.00000;  // cast as float
extern float kalman_x;
extern float kalman_x_last;
extern float kalman_p;
extern float kalman_p_last;
extern float kalman_k;
extern float kalman_q;
extern float kalman_r;
extern float kalman_x_temp;
extern float kalman_p_temp;
// end of Kalman variables

extern void KalmanInit();
extern float KalmanCalc (float altitude);
#endif
