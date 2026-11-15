/*
  File        : beepfunc.cpp
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.7 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Buzzer functions: firmware version beeping and reporting of
                the apogee / main altitudes with long and short beeps.
                beepAltitudeNew() is based on code written by Leo Nutz.
*/
#include "beepfunc.h"

boolean noContinuity = false;

boolean NoBeep = false;

const int pinSpeaker = 13;


int beepingFrequency;
int lastPin = -1;
int currentPinPos = 0;
int currentPin = -1;

void beepAltitude(long altitude)
{
  int i;
  int nbrLongBeep = 0;
  int nbrShortBeep = 0;
  // beep the altitude: one long beep per hundred, one short beep per ten
  // find how many digits
  if (altitude > 99)
  {
    // 1 long beep per hundred meter
    nbrLongBeep = int(altitude / 100);
    //then calculate the number of short beep
    nbrShortBeep = (altitude - (nbrLongBeep * 100)) / 10;
  }
  else
  {
    nbrLongBeep = 0;
    nbrShortBeep = (altitude / 10);
  }
  if (nbrLongBeep > 0)
    for (i = 1; i <  nbrLongBeep + 1 ; i++)
    {
      longBeep();
      delay(50);
    }

  if (nbrShortBeep > 0)
    for (i = 1; i <  nbrShortBeep + 1 ; i++)
    {
      shortBeep();
      delay(50);
    }

  delay(5000);

}

void beginBeepSeq()
{
  int i = 0;
  if (NoBeep == false)
  {
    for (i = 0; i < 10; i++)
    {
      tone(pinSpeaker, 1600, 1000);
      delay(50);
      noTone(pinSpeaker);
    }
    delay(1000);
  }
}
void longBeep()
{
  if (NoBeep == false)
  {
    tone(pinSpeaker, beepingFrequency, 1000);
    delay(1500);
    noTone(pinSpeaker);
  }
}
void shortBeep()
{
  if (NoBeep == false)
  {
    tone(pinSpeaker, beepingFrequency, 25);
    delay(300);
    noTone(pinSpeaker);
  }
}
void beepAltiVersion (int majorNbr, int minorNbr)
{
  int i;
  for (i = 0; i < majorNbr; i++)
  {
    longBeep();
  }
  for (i = 0; i < minorNbr; i++)
  {
    shortBeep();
  }
}
//================================================================
// The following is some code written by Leo Nutz and modified so that it works
// Output the maximum achieved altitude (apogee) via flashing LED / Buzzer
//================================================================

void longBeepRepeat( int digit ) {
#ifdef DEBUG
  SerialCom.println("longBeepRepeat: " );
  SerialCom.println( digit);
#endif
  int i;
  for ( i = 0; i < digit; i++ ) {
    if ( i > 0 ) {
      delay(250);
    }
    longBeep();
  }
}

void shortBeepRepeat( int digit ) {
#ifdef DEBUG
  SerialCom.println("shortBeepRepeat: " );
  SerialCom.println( digit);
#endif
  int i;
  for ( i = 0; i < digit; i++ ) {
    if ( i > 0 ) {
      delay(250);
    }
    shortBeep();
  }
}

void beepAltitudeNew( long value)
{
  // Buffer large enough for any unsigned long (10 digits) + '\0'.
  // The former 5 bytes buffer overflowed for altitudes >= 10000 (feet).
  char Apogee_String[11];

  // a negative altitude cannot be beeped, report 0
  if (value < 0)
    value = 0;

  ultoa((unsigned long) value, Apogee_String, 10); // radix 10 for decimal

  uint8_t length = strlen(Apogee_String);       // Get string length

  delay(3000);                                  // Pause for 3 seconds

  for (uint8_t i = 0; i < length; i++ )
  {
    delay(1000);                                // Pause 1 second for every digit output

    uint8_t digit = (Apogee_String[i] - '0');   // Convert ASCI to actual numerical digit
    // a zero digit is reported as 10 short beeps
    if ( digit == 0 ) {
      digit = 10;
    }
    shortBeepRepeat(digit);
  }
}
