/*
  File        : config.cpp
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.7 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Altimeter configuration management: default values, read and
                write of the configuration in the internal EEPROM, parsing of
                the configuration commands sent by the Android console and
                transmission of the configuration frame. Also provides the
                checksum helpers and the framed serial message writer.
*/
#include "config.h"

// servo output 1
const int pyroOut1 = 9;
// servo output 2
const int pyroOut2 = 10;
// servo output 3
const int pyroOut3 = 5;
// servo output 4
const int pyroOut4 = 6;

ConfigStruct config;
//================================================================
// Read and write in the microcontroller EEPROM
//================================================================
void defaultConfig()
{
  config.unit = 0;
  config.beepingMode = 0;
  config.outPut1 = 0;
  config.outPut2 = 1;
  config.outPut3 = 3;
  config.outPut1Delay = 0;
  config.outPut2Delay = 0;
  config.outPut3Delay = 0;
  config.mainAltitude = 50;
  config.superSonicYesNo = 0;
  config.beepingFrequency = 440;
  //config.separationVelocity = 10;
  config.nbrOfMeasuresForApogee = 5;
  config.endRecordAltitude = 3; // stop recording when landing define under which altitude we are not recording
  config.telemetryType = 0; //telemetry module type 0 is fast, 1 is average, 2 is slow
  config.superSonicDelay = 0;
  config.connectionSpeed = 38400;
  config.altimeterResolution = 0; //0 to 4 ie: from low resolution to high
  config.eepromSize = 512;
  config.noContinuity = 0;
  config.outPut4 = 3;
  config.outPut4Delay = 0;
  config.liftOffAltitude = 10;
  config.batteryType = 0; // 0= Unknown, 1= "2S (7.4 Volts)", 2 = "9 Volts",3 = "3S (11.1 Volts)
  config.recordingTimeout = 120; // seconds, 0 disables the flight loop safety timeout
  config.reserved1 = 0;
  config.reserved2 = 0;
  config.servoOnOff = 0;
  config.servo1OnPos = 60;
  config.servo2OnPos = 60;
  config.servo3OnPos = 60;
  config.servo4OnPos = 60;
  config.servo1OffPos = 20;
  config.servo2OffPos = 20;
  config.servo3OffPos = 20;
  config.servo4OffPos = 20;
  config.servoStayOn = 1;
  config.cksum = CheckSumConf(config);
}
boolean readAltiConfig() {
  // set the config to default values so that if any have not been configured we can use the default ones
  defaultConfig();
  int i;
  for ( i = 0; i < sizeof(config); i++ ) {
    *((char*)&config + i) = EEPROM.read(CONFIG_START + i);
  }

  if ( config.cksum != CheckSumConf(config) ) {
    return false;
  }
  return true;
}


/*
  write the config received by the console

*/


bool writeAltiConfigV2( char *p ) {

  char *str;
  int i = 0;
  int command = 0;
  long commandVal = 0;
  int strChk = 0;
  char msg[100] = "";

  while ((str = strtok_r(p, ",", &p)) != NULL) // delimiter is the comma
  {
    if (i == 1 || i == 2) {
      // never write past the end of msg, reject the command instead
      if (strlen(msg) + strlen(str) >= sizeof(msg))
        return false;
      strcat(msg, str);
      if (i == 1)
        command = atoi(str);
      else
        commandVal = atol(str);
    }
    if (i == 3) {
      strChk  =  atoi(str);
    }
    i++;

  }
  // we have a partial config
  if (i < 4)
    return false;
  // is the checksum invalid?
  if (msgChk(msg, sizeof(msg)) != strChk)
    return false;

  switch (command)
  {
    case 1:
      config.unit = (int) commandVal;
      break;
    case 2:
      config.beepingMode = (int)commandVal;
      break;
    case 3:
      config.outPut1 = (int) commandVal;
      break;
    case 4:
      config.outPut2 = (int) commandVal;
      break;
    case 5:
      config.outPut3 = (int) commandVal;
      break;
    case 6:
      config.mainAltitude = (int) commandVal;
      break;
    case 7:
      config.superSonicYesNo = (int) commandVal;
      break;
    case 8:
      config.outPut1Delay = (int) commandVal;
      break;
    case 9:
      config.outPut2Delay = (int)commandVal;
      break;
    case 10:
      config.outPut3Delay = (int) commandVal;
      break;
    case 11:
      config.beepingFrequency = (int) commandVal;
      break;
    case 12:
      config.nbrOfMeasuresForApogee = (int) commandVal;
      break;
    case 13:
      config.endRecordAltitude = (int) commandVal;
      break;
    case 14:
      config.telemetryType = (int) commandVal;
      break;
    case 15:
      config.superSonicDelay = (int) commandVal;
      break;
    case 16:
      config.connectionSpeed = commandVal;
      break;
    case 17:
      config.altimeterResolution = (int) commandVal;
      break;
    case 18:
      config.eepromSize = (int) commandVal;
      break;
    case 19:
      config.noContinuity = (int) commandVal;
      break;
    case 20:
      config.outPut4 = (int) commandVal;
      break;
    case 21:
      config.outPut4Delay = (int) commandVal;
      break;
    case 22:
      config.liftOffAltitude = (int) commandVal;
      break;
    case 23:
      config.batteryType = (int) commandVal;
      break;
    case 24:
      config.recordingTimeout = (int) commandVal;
      break;
    case 25:
      config.reserved1 = (int) commandVal;
      break;
    case 26:
      config.reserved2 = (int) commandVal;
      break;
    case 27:
      config.servoOnOff = (int) commandVal;
      break;
    case 28:
      config.servo1OnPos = (int) commandVal;
      break;
    case 29:
      config.servo2OnPos = (int) commandVal;
      break;
    case 30:
      config.servo3OnPos = (int) commandVal;
      break;
    case 31:
      config.servo4OnPos = (int) commandVal;
      break;
    case 32:
      config.servo1OffPos = (int) commandVal;
      break;
    case 33:
      config.servo2OffPos = (int) commandVal;
      break;
    case 34:
      config.servo3OffPos = (int) commandVal;
      break;
    case 35:
      config.servo4OffPos = (int) commandVal;
      break;
    case 36:
      config.servoStayOn = (int) commandVal;
      break;
  }

  // add checksum
  config.cksum = CheckSumConf(config);

  return true;
}
//////////////////////////////////////////////////////////////////////////////////////
void writeConfigStruc()
{
  int i;
  for ( i = 0; i < sizeof(config); i++ ) {
    EEPROM.write(CONFIG_START + i, *((char*)&config + i));
  }
}

/*
  Send the configuration to the console:
  $alticonfig,<fields>,<checksum>;
  The frame is streamed to the serial port (no 150 bytes buffer that could
  overflow when the fields hold large values).
*/
void printAltiConfig()
{
  bool ret = readAltiConfig();
  if (!ret)
    SerialCom.print(F("invalid conf"));

  frameBegin();
  framePrint(F("alticonfig,"));
  framePrintField(config.unit);
  framePrintField(config.beepingMode);
  framePrintField(config.outPut1);
  framePrintField(config.outPut2);
  framePrintField(config.outPut3);
  framePrintField(config.superSonicYesNo);
  framePrintField(config.mainAltitude);
  // altimeter name
  framePrint(F(BOARD_FIRMWARE ","));
  framePrintField(MAJOR_VERSION);
  framePrintField(MINOR_VERSION);
  framePrintField(config.outPut1Delay);
  framePrintField(config.outPut2Delay);
  framePrintField(config.outPut3Delay);
  framePrintField(config.beepingFrequency);
  framePrintField(config.nbrOfMeasuresForApogee);
  framePrintField(config.endRecordAltitude);
  // unused but kept for compatibility with the other altimeters
  framePrintField(config.telemetryType);
  framePrintField(config.superSonicDelay);
  framePrintField(config.connectionSpeed);
  framePrintField(config.altimeterResolution);
  // unused but kept for compatibility with the other altimeters
  framePrintField(config.eepromSize);
  // unused but kept for compatibility with the other altimeters
  framePrintField(config.noContinuity);
  framePrintField(config.outPut4);
  framePrintField(config.outPut4Delay);
  framePrintField(config.liftOffAltitude);
  framePrintField(config.batteryType);
  framePrintField(config.recordingTimeout);
  framePrintField(config.reserved1);   // for future use
  framePrintField(config.reserved2);   // for future use
  framePrintField(config.servoOnOff);  // use the servo as a switch
  framePrintField(config.servo1OnPos);
  framePrintField(config.servo2OnPos);
  framePrintField(config.servo3OnPos);
  framePrintField(config.servo4OnPos);
  framePrintField(config.servo1OffPos);
  framePrintField(config.servo2OffPos);
  framePrintField(config.servo3OffPos);
  framePrintField(config.servo4OffPos);
  // leave the servo on after it has been triggered
  framePrintField(config.servoStayOn);
  frameEnd();
}
bool CheckValideBaudRate(long baudRate)
{
  bool valid = false;
  if (baudRate == 300 ||
      baudRate == 1200 ||
      baudRate == 2400 ||
      baudRate == 4800 ||
      baudRate == 9600 ||
      baudRate == 14400 ||
      baudRate == 19200 ||
      baudRate == 28800 ||
      baudRate == 38400 ||
      baudRate == 57600 ||
      baudRate == 115200 ||
      baudRate == 230400)
    valid = true;
  return valid;
}


/*
    Calculate the checksum for the structure

*/
unsigned int CheckSumConf( ConfigStruct cnf)
{
  int i;
  unsigned int chk = 0;

  for (i = 0; i < (sizeof(cnf) - sizeof(int)); i++)
    chk += *((char*)&cnf + i);

  return chk;
}
/*


*/
unsigned int msgChk( char * buffer, long length ) {

  long index;
  unsigned int checksum;

  for ( index = 0L, checksum = 0; index < length; checksum += (unsigned int) buffer[index++] );
  return (unsigned int) ( checksum % 256 );

}

/*
  Framed serial message writer.
  A frame is "$" + payload + checksum + ";\n" where checksum is the sum of the
  payload characters modulo 256 (same algorithm as msgChk()).
*/
static unsigned int frameChk = 0;

void frameBegin()
{
  frameChk = 0;
  SerialCom.print('$');
}

void framePrint(const char *str)
{
  while (*str) {
    frameChk += (unsigned int) *str;
    SerialCom.write(*str++);
  }
}

void framePrint(const __FlashStringHelper *str)
{
  const char *p = (const char *) str;
  char c;
  while ((c = pgm_read_byte(p++)) != 0) {
    frameChk += (unsigned int) c;
    SerialCom.write(c);
  }
}

// Print a numeric value followed by a comma
void framePrintField(long value)
{
  char temp[13];
  ltoa(value, temp, 10);
  framePrint(temp);
  framePrint(",");
}

// Print the checksum and terminate the frame
void frameEnd()
{
  char temp[6];
  utoa(frameChk % 256, temp, 10);
  SerialCom.print(temp);
  SerialCom.print(F(";\n"));
}
