/*
  File        : config.h
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.7 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Build time configuration (sensor selection, debug), firmware
                version, pin declarations, the EEPROM configuration structure,
                flight detection constants and the serial helper functions used
                to talk to the Android console.

  Required libraries:
    Servo (Arduino)
    EEPROM, Wire (bundled with the AVR core)
    BMP280 library only if the BMP280 sensor is selected
*/
#ifndef _CONFIG_H
#define _CONFIG_H

/////////////// config changes start here ///////////

// Choose the pressure sensor that you are using.
// For most boards the pressure sensor is either a BMP085 or a BMP180.
// Note that the BMP085 and BMP180 are compatible, no need to use a BMP180 library.
#define BMP085_180

// If you have a custom ATMega 328 board using a BMP280 pressure sensor
//#define BMP280

// Uncomment for additional debugging messages on the serial port
//#define SERIAL_DEBUG
#undef SERIAL_DEBUG

////////////// config changes end here /////////////
//////////// do not change anything after unless you know what you are doing /////////////////////

// Firmware version reported to the Android console.
// Do not change it unless the console supports the new version.
#define MAJOR_VERSION 1
#define MINOR_VERSION 7
#define CONFIG_START 32

#define BOARD_FIRMWARE "AltiServo"

#define SerialCom Serial

// Size of the buffer receiving a serial command (including the final '\0').
// Longer commands are discarded instead of overflowing the buffer.
#define CMD_BUFFER_SIZE 200

// Landing detection: the altitude must stay within +/- LANDING_ALT_TOLERANCE
// meters for at least LANDING_STABLE_TIME ms to consider that we have landed.
// The same "altitude is stable" detector is used by the recording timeout.
#define LANDING_ALT_TOLERANCE 2
#define LANDING_STABLE_TIME 3000UL

// Time (ms) after which an output that has been fired is considered complete
// and the servo is moved back to its off position (if servoStayOn == 0)
#define OUTPUT_ON_TIME 1000UL

#include "Arduino.h"
// Used for writing in the microcontroller internal EEPROM
#include <EEPROM.h>

// Servo output pins (defined in config.cpp)
extern const int pyroOut1;
extern const int pyroOut2;
extern const int pyroOut3;
extern const int pyroOut4;

struct ConfigStruct {
  int unit;             // 0 = meter 1 = feet
  int beepingMode;      // decide which way you want to report the altitude
  int outPut1;          // assign a function to each output
  int outPut2;
  int outPut3;
  int mainAltitude;     // deployment altitude for the main chute
  int superSonicYesNo;  // if set to yes do not do any altitude measurement when the altimeter starts
  int outPut1Delay;     // delay output by x ms
  int outPut2Delay;
  int outPut3Delay;
  int beepingFrequency; // this beeping frequency can be changed
  int nbrOfMeasuresForApogee; // how many measures to decide that apogee has been reached
  int endRecordAltitude;  // stop recording when landing, define under which altitude we are not recording
  int telemetryType;    // telemetry module type 0 is fast, 1 is average, 2 is slow
  int superSonicDelay;  // nbr of ms during which we ignore any altitude measurements
  long connectionSpeed; // altimeter connection baud rate
  int altimeterResolution; // BMP sensor resolution
  int eepromSize;       // size of the eeprom used
  int noContinuity;
  int outPut4;
  int outPut4Delay;
  int liftOffAltitude;  // lift off altitude in meters
  int batteryType;      // 0= Unknown, 1= "2S (7.4 Volts)", 2 = "9 Volts", 3 = "3S (11.1 Volts)"
  int recordingTimeout; // in seconds, safety timeout of the flight loop (0 = disabled)
  int reserved1;        // for future use
  int reserved2;        // for future use
  int servoOnOff;       // 0 use angle, 1 servo is used as an on/off switch
  int servo1OnPos;
  int servo2OnPos;
  int servo3OnPos;
  int servo4OnPos;
  int servo1OffPos;
  int servo2OffPos;
  int servo3OffPos;
  int servo4OffPos;
  int servoStayOn;
  int cksum;
};
extern ConfigStruct config;

extern void defaultConfig();
extern boolean readAltiConfig();
extern bool writeAltiConfigV2( char * );
extern void printAltiConfig();
extern void writeConfigStruc();
extern bool CheckValideBaudRate(long);
extern unsigned int CheckSumConf( ConfigStruct );
extern unsigned int msgChk( char * buffer, long length );

// Framed serial messages ("$<payload><checksum>;\n") written directly to the
// serial port while the checksum is computed on the fly. The bytes sent are
// identical to the former strcat()/msgChk() implementation but no large RAM
// buffer is needed anymore.
extern void frameBegin();
extern void framePrint(const char *str);
extern void framePrint(const __FlashStringHelper *str);
extern void framePrintField(long value);
extern void frameEnd();
#endif
