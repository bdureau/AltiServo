/*
  File        : beepfunc.h
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.7 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Declarations of the buzzer functions.
*/
#ifndef _BEEPFUNC_H
#define _BEEPFUNC_H
#include "config.h"
#include "Arduino.h"
extern boolean noContinuity;
extern boolean NoBeep;
extern const int pinSpeaker;
extern int beepingFrequency;

extern void beepAltitude(long altitude);
extern void beginBeepSeq();
extern void longBeep();
extern void shortBeep();
extern void beepAltiVersion (int majorNbr, int minorNbr);
extern void longBeepRepeat( int digit );
extern void shortBeepRepeat( int digit );
extern void beepAltitudeNew( long value);
#endif
