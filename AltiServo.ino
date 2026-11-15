/*
  File        : AltiServoV1_7.ino
  Project     : AltiServo - Rocket servo altimeter
  Version     : 1.6 (bug fix release)
  Author      : Boris du Reau
  Copyright   : Boris du Reau 2012-2026
  Description : Main sketch. Board triggering up to 4 servos on events during
                a rocket flight (lift off, altitude, timer, apogee, main,
                landing). It uses a BMP085 or BMP180 pressure sensor and an
                ATmega 328. The altimeter is configured and monitored through
                the serial port by the Android console.

  For the BMP085 or BMP180 pressure sensor
  Connect VCC of the BMP085 sensor to 5.0V! make sure that you are using the 5V sensor (GY-65 model for the BMP085)
  Connect GND to Ground
  Connect SCL to i2c clock - on 328 Arduino Uno/Duemilanove/etc thats Analog 5
  Connect SDA to i2c data - on 328 Arduino Uno/Duemilanove/etc thats Analog 4
  EOC is not used, it signifies an end of conversion

  Major changes on version 1.0
  Altimeter initial version
  Major changes on version 1.1
  code clean up
  adding checksum
  Major changes on version 1.2
  Allow multiple drogue or main
  added landing and lift off events
  Major changes on version 1.3
  Optimise the code so that it uses less global variables
  Major changes on version 1.4
  Changes to the config
  Change to the sensor lib
  Major changes on version 1.5
  Compatibility with latest console app
  Major changes on version 1.6
  Compatibility with latest console app
  Major changes on version 1.7 (serial protocol unchanged)
  - landing is detected when the altitude is stable instead of using an
    instantaneous velocity that was always 0 under parachute
  - telemetry fields are printed as long values (flight time was wrapping
    after 32.7 seconds)
  - no buffer overflow when beeping altitudes >= 10000
  - nbrOfMeasuresForApogee = 0 no longer prevents apogee detection
  - each serial command is executed only once after a flight
  - serial command buffer is bounded
  - configuration and telemetry frames are streamed (no fixed size buffer)
  - the apogee altitude is the maximum altitude reached
  - recordingTimeout is used as a safety timeout of the flight loop
  - resetFlight() fully re-arms the altimeter
*/
#include <Servo.h>
// altimeter configuration lib
#include "config.h"
#include <Wire.h> // I2C library

#ifdef BMP085_180
#include "Bear_BMP085.h"
#endif

#ifdef BMP280
#include <BMP280.h>
#define P0 1013.25
#endif

#include "kalman.h"
#include "beepfunc.h"

//////////////////////////////////////////////////////////////////////
// Global variables
//////////////////////////////////////////////////////////////////////
#ifdef BMP085_180
BMP085 bmp;
#endif
#ifdef BMP280
BMP280 bmp;
#endif

// ground level altitude
long initialAltitude;
long liftoffAltitude;
// highest altitude measured since the last descending measure
long lastAltitude;
// current altitude
long currAltitude;
// apogee altitude
long apogeeAltitude;
long mainAltitude;
boolean liftOff = false;
unsigned long initialTime;
boolean FastReading = false;

// nbr of measures to do so that we are sure that apogee has been reached
unsigned long measures = 5;
unsigned long mainDeployAltitude;

// pins used by the jumpers
const int pinAltitude1 = 8;
const int pinAltitude2 = 7;

// soft configuration
boolean softConfigValid = false;

float FEET_IN_METER = 1;

boolean Output1Fired = false;
boolean Output2Fired = false;
boolean Output3Fired = false;
boolean Output4Fired = false;

boolean telemetryEnable = false;

boolean allApogeeFiredComplete = false;
boolean allMainFiredComplete = false;
boolean allTimerFiredComplete = false;
boolean allLiftOffFiredComplete = false;
boolean allLandingFiredComplete = false;
boolean allAltitudeFiredComplete = false;

Servo Servo1;
Servo Servo2;
Servo Servo3;
Servo Servo4;

unsigned long lastTelemetry = 0;

//////////////////////////////////////////////////////////////////////
// Function prototypes
//////////////////////////////////////////////////////////////////////
double ReadAltitude();
long measureGroundAltitude();
unsigned long getApogeeMeasures();
void initAlti();
void setEventState(int pyroOut, boolean state);
void SendTelemetry(long sampleTime, int freq);
void recordAltitude();
void MainMenu();
boolean readCommand(char *commandbuffer);
void interpretCommandBuffer(char *commandbuffer);
void resetFlight();
void fireOutput(int pin, boolean On);
void sendTestTram();

#ifdef BMP085_180
double ReadAltitude()
{
  return KalmanCalc(bmp.readAltitude());
}
#endif
#ifdef BMP085_180_STM32
double ReadAltitude()
{
  return KalmanCalc(bmp.readAltitude());
}
#endif
#ifdef BMP280
// Only used by BMP280
double ReadAltitude()
{
  double T, P, A;
  char result = bmp.startMeasurment();
  if (result != 0) {
    delay(result);
    result = bmp.getTemperatureAndPressure(T, P);
    A = KalmanCalc(bmp.altitude(P, P0));
  }
  return A;
}
#endif

/*
   measureGroundAltitude()
   Average of 10 altitude readings, used as the ground reference
*/
long measureGroundAltitude()
{
  long sum = 0;
  for (int i = 0; i < 10; i++) {
    sum += ReadAltitude();
    delay(50);
  }
  return (long)(sum / 10.0);
}

/*
   getApogeeMeasures()
   Number of consecutive descending measures required to detect apogee.
   Never returns 0: with 0 the countdown used for the apogee detection
   would wrap around and apogee would never be detected.
*/
unsigned long getApogeeMeasures()
{
  if (config.nbrOfMeasuresForApogee < 1)
    return 1;
  return config.nbrOfMeasuresForApogee;
}

/*
   initAlti()
   Initialise the flight variables and the servos from the configuration
*/
void initAlti() {
  // set main altitude (if in feet convert to metrics)
  if (config.unit == 0)
    FEET_IN_METER = 1;
  else
    FEET_IN_METER = 3.28084 ;

  mainDeployAltitude = int(config.mainAltitude / FEET_IN_METER);
  // beepFrequency
  beepingFrequency = config.beepingFrequency;

  allApogeeFiredComplete = false;
  allMainFiredComplete = false;
  allTimerFiredComplete = false;
  allLiftOffFiredComplete = false;
  allLandingFiredComplete = false;
  allAltitudeFiredComplete = false;

  liftOff = false;
  apogeeAltitude = 0;
  mainAltitude = 0;

  // initialise the output pins
  Servo1.attach(pyroOut1);
  Servo2.attach(pyroOut2);
  Servo3.attach(pyroOut3);
  Servo4.attach(pyroOut4);

  // reset all servo positions
  fireOutput(pyroOut1, false);
  fireOutput(pyroOut2, false);
  fireOutput(pyroOut3, false);
  fireOutput(pyroOut4, false);

  Output1Fired = false;
  Output2Fired = false;
  Output3Fired = false;
  Output4Fired = false;

  lastAltitude = 0;
}
//================================================================
// Start program
//================================================================
void setup()
{
  int val = 0;     // variable to store the read value
  int val1 = 0;    // variable to store the read value

  // Read altimeter soft coded configuration
  softConfigValid = readAltiConfig();

  // check if configuration is valid
  if (!softConfigValid)
  {
    // default values
    defaultConfig();
    writeConfigStruc();
  }

  // if the baud rate is invalid let's default it
  if (!CheckValideBaudRate(config.connectionSpeed))
  {
    config.connectionSpeed = 38400;
    writeConfigStruc();
  }
  SerialCom.print(F("Start program\n"));
  initAlti();

  // init Kalman filter
  KalmanInit();

  // initialise the connection
  Wire.begin();

  // You can change the baud rate here
  // and change it to 57600, 115200 etc..
  config.connectionSpeed = 38400;
  SerialCom.begin(config.connectionSpeed);
  // software pull up so that all bluetooth modules work!!! took me a good day to figure it out
  pinMode(PD0, INPUT_PULLUP);

  // Pressure sensor initialisation
#ifdef BMP085_180
  // Note that BMP180 is compatible with the BMP085 library
  // Low res should work better at high speed
  if (!bmp.begin( config.altimeterResolution)) {
    Serial.println(F("Could not find a valid BMP085 sensor, check wiring!"));
    while (1) {
      shortBeep();
      delay(500);
      shortBeep();
      delay(500);
      longBeep();
      delay(500);
    }
  }
#endif

#ifdef BMP280
  bmp.begin();
  bmp.setOversampling(config.altimeterResolution)
#endif

  pinMode(pinSpeaker, OUTPUT);

  pinMode(pinAltitude1, INPUT);
  pinMode(pinAltitude2, INPUT);

  digitalWrite(pinSpeaker, LOW);

  // initialisation give the version of the altimeter
  // One long beep per major number and One short beep per minor revision
  // For example version 1.2 would be one long beep and 2 short beep
  beepAltiVersion(MAJOR_VERSION, MINOR_VERSION);

  // number of measures to do to detect Apogee
  measures = getApogeeMeasures();

  if (!softConfigValid)
  {
    // initialise the deployment altitude for the main
    mainDeployAltitude = 100;

    // On the Alti duo when you close the jumper you set it to 1
    // val is the left jumper and val1 is the right jumper
    // as of version 1.4 only use the jumper if no valid soft configuration
    val = digitalRead(pinAltitude1);
    val1 = digitalRead(pinAltitude2);
    if (val == 0 && val1 == 0)
    {
      mainDeployAltitude = 50;
    }
    if (val == 0 && val1 == 1)
    {
      mainDeployAltitude = 100;
    }
    if (val == 1 && val1 == 0)
    {
      mainDeployAltitude = 150;
    }
    if (val == 1 && val1 == 1)
    {
      mainDeployAltitude = 200;
    }
  }

  // let's do some dummy altitude reading
  // to initialise the Kalman filter
  for (int i = 0; i < 50; i++) {
    ReadAltitude();
  }

  // let's read the launch site altitude
  initialAltitude = measureGroundAltitude();
  lastAltitude = 0;
  liftoffAltitude = config.liftOffAltitude;
}
/*
   setEventState
*/
void setEventState(int pyroOut, boolean state)
{
  if (pyroOut == pyroOut1)
  {
    Output1Fired = state;
#ifdef SERIAL_DEBUG
    SerialCom.println(F("Output1Fired"));
#endif
  }

  if (pyroOut == pyroOut2)
  {
    Output2Fired = state;
#ifdef SERIAL_DEBUG
    SerialCom.println(F("Output2Fired"));
#endif
  }

  if (pyroOut == pyroOut3)
  {
    Output3Fired = state;
#ifdef SERIAL_DEBUG
    SerialCom.println(F("Output3Fired"));
#endif
  }

  if (pyroOut == pyroOut4)
  {
    Output4Fired = state;
#ifdef SERIAL_DEBUG
    SerialCom.println(F("Output4Fired"));
#endif
  }
}
/*
   SendTelemetry(long sampleTime, int freq)
   Send telemetry so that we can plot the flight.
   Frame (unchanged):
   $telemetry,alt,liftoff,apogee,apogeeAlt,main,mainAlt,landed,time,
   -1,-1,-1,-1,-1,temperature,checksum;
   All numeric fields are printed as long values. With the former "%i"
   format the flight time was wrapping after 32767 ms.
*/
void SendTelemetry(long sampleTime, int freq) {
  if (telemetryEnable && (millis() - lastTelemetry) > (unsigned long)freq) {
    lastTelemetry = millis();
    // check liftoff
    int li = 0;
    if (liftOff)
      li = 1;

    // check apogee
    int ap = 0;
    if (allApogeeFiredComplete)
      ap = 1;

    // check main
    int ma = 0;
    if (allMainFiredComplete)
      ma = 1;
    int landed = 0;
    if ( allMainFiredComplete && currAltitude < 10)
      landed = 1;

    frameBegin();
    framePrint(F("telemetry,"));
    framePrintField(currAltitude);
    framePrintField(li);
    framePrintField(ap);
    framePrintField(apogeeAltitude);
    framePrintField(ma);
    framePrintField(mainAltitude);
    framePrintField(landed);
    framePrintField(sampleTime);
    // no continuity
    framePrint(F("-1,-1,-1,-1,"));
    // no battery voltage
    framePrint(F("-1,"));
    // temperature
    float temperature = bmp.readTemperature();
    framePrintField((int)temperature);
    frameEnd();
  }
}
//================================================================
// Main loop which calls the menu
//================================================================
void loop()
{
  MainMenu();
}

//================================================================
// Function:  recordAltitude()
// called for normal recording
//================================================================
void recordAltitude()
{
  boolean exitLoop = false;
  boolean apogeeReadyToFire = false;
  boolean mainReadyToFire = false;
  boolean landingReadyToFire = false;
  boolean liftOffReadyToFire = false;
  unsigned long apogeeStartTime = 0;
  unsigned long mainStartTime = 0;
  unsigned long landingStartTime = 0;
  unsigned long liftOffStartTime = 0;
  boolean ignoreAltiMeasure = false;
  unsigned long altitudeStartTime[] = {0, 0, 0, 0};

  // "altitude is stable" detector used for the landing detection and the
  // recording timeout: reference altitude and time since it is within
  // +/- LANDING_ALT_TOLERANCE meters
  long stableRefAltitude = 0;
  unsigned long stableRefTime = millis();

  boolean liftOffHasFired = false;
  // hold the state of all our outputs
  boolean outputHasFired[4] = {false, false, false, false};
  boolean OutputFiredComplete[4] = {false, false, false, false};
  int OutputDelay[4] = {0, 0, 0, 0};
  OutputDelay[0] = config.outPut1Delay;
  OutputDelay[1] = config.outPut2Delay;
  OutputDelay[2] = config.outPut3Delay;
  OutputDelay[3] = config.outPut4Delay;

  // 0 = main 1 = drogue 2 = timer 3 = disable 4 = landing 5 = liftoff 6 = altitude
  int OutputType[4] = {3, 3, 3, 3};
  OutputType[0] = config.outPut1;
  OutputType[1] = config.outPut2;
  OutputType[2] = config.outPut3;
  OutputType[3] = config.outPut4;

  int OutputPins[4] = { -1, -1, -1, -1};
  if (config.outPut1 != 3)
    OutputPins[0] = pyroOut1;
  if (config.outPut2 != 3)
    OutputPins[1] = pyroOut2;
  if (config.outPut3 != 3)
    OutputPins[2] = pyroOut3;
  if (config.outPut4 != 3)
    OutputPins[3] = pyroOut4;

  if (config.outPut1 == 3) Output1Fired = true;
  if (config.outPut2 == 3) Output2Fired = true;
  if (config.outPut3 == 3) Output3Fired = true;
  if (config.outPut4 == 3) Output4Fired = true;

#ifdef SERIAL_DEBUG
  SerialCom.println(F("Config delay:"));
  SerialCom.println(config.outPut1Delay);
  SerialCom.println(config.outPut2Delay);
  SerialCom.println(config.outPut3Delay);
  SerialCom.println(config.outPut4Delay);
#endif

  while (!exitLoop )
  {
    // read current altitude
    currAltitude = (ReadAltitude() - initialAltitude);
    if (liftOff)
      SendTelemetry(millis() - initialTime, 200);
    if (( currAltitude > liftoffAltitude)  && !liftOff  && !allMainFiredComplete )
    {
      liftOff = true;
      SendTelemetry(0, 200);
      // save the time
      initialTime = millis();
      if (config.superSonicYesNo == 1)
        ignoreAltiMeasure = true;
    }
    if (liftOff)
    {
#ifdef SERIAL_DEBUG
      SerialCom.println(F("we have lift off\n"));
#endif
      stableRefAltitude = currAltitude;
      stableRefTime = millis();

      // loop until all the events have been fired
      while (liftOff)
      {
        unsigned long currentTime;

        currAltitude = (ReadAltitude() - initialAltitude);
        currentTime = millis() - initialTime;

        // update the "altitude is stable" detector
        if (labs(currAltitude - stableRefAltitude) > LANDING_ALT_TOLERANCE) {
          stableRefAltitude = currAltitude;
          stableRefTime = millis();
        }
        boolean altitudeIsStable = (millis() - stableRefTime) >= LANDING_STABLE_TIME;

        // Landing detection: once the main has been deployed, we have landed
        // when the altitude has not changed for LANDING_STABLE_TIME ms.
        // The former code was using the velocity between two consecutive
        // samples (~12 ms apart) with an altitude rounded to 1 m: the
        // computed velocity was always 0 under parachute, so the landing
        // event was fired right after the main deployment.
        if (allMainFiredComplete && !allLandingFiredComplete && !landingReadyToFire && altitudeIsStable) {
          landingReadyToFire = true;
          landingStartTime = millis();
        }
        SendTelemetry(currentTime, 200);

        if (!liftOffHasFired && !liftOffReadyToFire) {
          liftOffReadyToFire = true;
          liftOffStartTime = millis();
        }

        if (!allLiftOffFiredComplete) {
          // fire all liftoff that are ready
          for (int li = 0; li < 4; li++ ) {
            if (!outputHasFired[li] && ((millis() - liftOffStartTime) >= (unsigned long)OutputDelay[li] ) && OutputType[li] == 5) {
              fireOutput(OutputPins[li], true);
              outputHasFired[li] = true;
            }
          }
          for (int li = 0; li < 4; li++ ) {
            if ((millis() - liftOffStartTime ) >= (OUTPUT_ON_TIME + OutputDelay[li])  && !OutputFiredComplete[li] && OutputType[li] == 5)
            {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[li], false);
              setEventState(OutputPins[li], true);
              OutputFiredComplete[li] = true;
            }
          }

          allLiftOffFiredComplete = true;

          for (int li = 0; li < 4; li++ ) {
            if (!OutputFiredComplete[li] && OutputType[li] == 5)
            {
              allLiftOffFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }

        // altitude events
        if (!allAltitudeFiredComplete) {
          // fire all altitude that are ready
          for (int al = 0; al < 4; al++ ) {
            if (!outputHasFired[al] && ((currAltitude >= OutputDelay[al]) ) && OutputType[al] == 6) {
              fireOutput(OutputPins[al], true);
              outputHasFired[al] = true;
              altitudeStartTime[al] = millis();
            }
          }
          for (int al = 0; al < 4; al++ ) {
            if (( millis()  >= (OUTPUT_ON_TIME + altitudeStartTime[al]))  && !OutputFiredComplete[al] && OutputType[al] == 6 && outputHasFired[al])
            {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[al], false);
              setEventState(OutputPins[al], true);
              OutputFiredComplete[al] = true;
            }
          }

          allAltitudeFiredComplete = true;

          for (int al = 0; al < 4; al++ ) {
            if (!OutputFiredComplete[al] && OutputType[al] == 6)
            {
              allAltitudeFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }
        if (!allTimerFiredComplete) {
          // fire all timers that are ready
          for (int ti = 0; ti < 4; ti++ ) {
            if (!outputHasFired[ti] && ((currentTime >= (unsigned long)OutputDelay[ti]) ) && OutputType[ti] == 2) {
              fireOutput(OutputPins[ti], true);
              outputHasFired[ti] = true;
            }
          }
          for (int ti = 0; ti < 4; ti++ ) {
            if ((currentTime  >= (OUTPUT_ON_TIME + OutputDelay[ti]))  && !OutputFiredComplete[ti] && OutputType[ti] == 2)
            {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[ti], false);

              setEventState(OutputPins[ti], true);
              OutputFiredComplete[ti] = true;
            }
          }

          allTimerFiredComplete = true;

          for (int ti = 0; ti < 4; ti++ ) {
            if (!OutputFiredComplete[ti] && OutputType[ti] == 2)
            {
              allTimerFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }

        if (config.superSonicYesNo == 1)
        {
          // are we still in supersonic mode?
          if (currentTime > 3000)
            ignoreAltiMeasure = false;
        }
        if (currAltitude < lastAltitude && !apogeeReadyToFire  && !ignoreAltiMeasure )
        {
          if (measures > 0)
            measures = measures - 1;
          if (measures == 0)
          {
            // fire drogue
            apogeeReadyToFire = true;
            apogeeStartTime = millis();
            // lastAltitude holds the highest altitude reached, which is the
            // real apogee. currAltitude is already a few measures lower.
            apogeeAltitude = lastAltitude;
          }
        }
        else
        {
          lastAltitude = currAltitude;
          // number of measures to do to detect Apogee
          measures = getApogeeMeasures();
        }
        if (apogeeReadyToFire && !allApogeeFiredComplete)
        {
          // fire all drogues if delay ok
          for (int ap = 0; ap < 4; ap++ ) {
            if (!outputHasFired[ap] && ((millis() - apogeeStartTime) >= (unsigned long)OutputDelay[ap]) && OutputType[ap] == 1) {
              fireOutput(OutputPins[ap], true);
              outputHasFired[ap] = true;
            }
          }

          for (int ap = 0; ap < 4; ap++ ) {
            if ((millis() - apogeeStartTime ) >= (OUTPUT_ON_TIME + OutputDelay[ap]) && !OutputFiredComplete[ap] && OutputType[ap] == 1)
            {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[ap], false);
              setEventState(OutputPins[ap], true);
              OutputFiredComplete[ap] = true;
            }
          }

          allApogeeFiredComplete = true;

          for (int ap = 0; ap < 4; ap++ ) {
            if (!OutputFiredComplete[ap] && OutputType[ap] == 1)
            {
              allApogeeFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }

        if ((currAltitude  < (long)mainDeployAltitude) && allApogeeFiredComplete && !mainReadyToFire && !allMainFiredComplete)
        {
          // Deploy main chute X meters or feet before landing...
          mainReadyToFire = true;
#ifdef SERIAL_DEBUG
          SerialCom.println(F("preparing main"));
#endif
          mainStartTime = millis();

          mainAltitude = currAltitude;
#ifdef SERIAL_DEBUG
          SerialCom.println(F("main altitude"));
          SerialCom.println(mainAltitude);
#endif
        }
        if (mainReadyToFire && !allMainFiredComplete)
        {
          // fire main
#ifdef SERIAL_DEBUG
          SerialCom.println(F("firing main"));
#endif
          for (int ma = 0; ma < 4; ma++ ) {
            if (!outputHasFired[ma] && ((millis() - mainStartTime) >= (unsigned long)OutputDelay[ma]) && OutputType[ma] == 0) {
              fireOutput(OutputPins[ma], true);
              outputHasFired[ma] = true;
            }
          }

          for (int ma = 0; ma < 4; ma++ ) {
            if ((millis() - mainStartTime ) >= (OUTPUT_ON_TIME + OutputDelay[ma]) && !OutputFiredComplete[ma] && OutputType[ma] == 0)
            {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[ma], false);
              setEventState(OutputPins[ma], true);
              OutputFiredComplete[ma] = true;
            }
          }
          allMainFiredComplete = true;

          for (int ma = 0; ma < 4; ma++ ) {
            if (!OutputFiredComplete[ma] && OutputType[ma] == 0)
            {
              allMainFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }

        if (landingReadyToFire && !allLandingFiredComplete)
        {
          // fire all landing that are ready
          for (int la = 0; la < 4; la++ ) {
            if (!outputHasFired[la] && ((millis() - landingStartTime) >= (unsigned long)OutputDelay[la] ) && OutputType[la] == 4) {
              fireOutput(OutputPins[la], true);
              outputHasFired[la] = true;
            }
          }
          for (int la = 0; la < 4; la++ ) {
            if ((millis() - landingStartTime ) >= (OUTPUT_ON_TIME + OutputDelay[la])  && !OutputFiredComplete[la] && OutputType[la] == 4)
            {
              // turn off servo
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[la], false);

              setEventState(OutputPins[la], true);
              OutputFiredComplete[la] = true;
            }
          }

          allLandingFiredComplete = true;

          for (int la = 0; la < 4; la++ ) {
            if (!OutputFiredComplete[la] && OutputType[la] == 4)
            {
              allLandingFiredComplete = false;
            }
          }
          SendTelemetry(millis() - initialTime, 200);
        }

        // Safety timeout: if the flight is not over after recordingTimeout
        // seconds and the altitude is stable, the rocket is on the ground
        // (apogee or main never detected, landed above the main altitude,
        // false lift off detection...). Stop the flight loop so that the
        // altimeter beeps the altitudes and accepts commands again.
        // Outputs that have not fired yet are NOT fired.
        if (config.recordingTimeout > 0
            && (millis() - initialTime) > ((unsigned long)config.recordingTimeout * 1000UL)
            && altitudeIsStable
            && !(allMainFiredComplete && allLandingFiredComplete))
        {
#ifdef SERIAL_DEBUG
          SerialCom.println(F("recording timeout"));
#endif
          // move back the servos that are still on
          for (int i = 0; i < 4; i++ ) {
            if (outputHasFired[i] && !OutputFiredComplete[i]) {
              if (config.servoStayOn == 0)
                fireOutput(OutputPins[i], false);
              setEventState(OutputPins[i], true);
              OutputFiredComplete[i] = true;
            }
          }
          if (!apogeeReadyToFire)
            apogeeAltitude = lastAltitude;
          // flag all the phases as complete: this ends the flight loop and
          // prevents a new lift off detection until the altimeter is re-armed
          allApogeeFiredComplete = true;
          allMainFiredComplete = true;
          allLandingFiredComplete = true;
        }

        if (allMainFiredComplete && allLandingFiredComplete)
        {
#ifdef SERIAL_DEBUG
          SerialCom.println(F("all event have fired"));
#endif
          liftOff = false;
          exitLoop = true;
          SendTelemetry(millis() - initialTime, 500);
        }
      }
    }
  }
}

/*
   readCommand(char *commandbuffer)
   Read the characters available on the serial port.
   Returns true when a complete command (terminated by ';') is in the buffer.
   The buffer is bounded: a command longer than CMD_BUFFER_SIZE - 1
   characters is discarded instead of overwriting the memory.
*/
boolean readCommand(char *commandbuffer)
{
  static int i = 0;
  static boolean overflow = false;

  while (SerialCom.available())
  {
    char readVal = SerialCom.read();
    if (readVal == ';')
    {
      commandbuffer[i] = '\0';
      boolean valid = !overflow;
      i = 0;
      overflow = false;
      if (valid)
        return true;
      // the command was too long, drop it and keep reading
    }
    else if (readVal != '\n')
    {
      if (i < CMD_BUFFER_SIZE - 1)
        commandbuffer[i++] = readVal;
      else
        overflow = true;
    }
  }
  return false;
}

//================================================================
// Main menu to interpret all the commands sent by the altimeter console
//================================================================
void MainMenu()
{
  static char commandbuffer[CMD_BUFFER_SIZE];

  if (FastReading == false)
  {
    currAltitude = (ReadAltitude() - initialAltitude);
    if (liftOff)
      SendTelemetry(millis() - initialTime, 200);
    if (currAltitude > liftoffAltitude)
    {
      recordAltitude();
    }
    else
    {
      SendTelemetry(0, 500);
    }

    // the flight is over: beep the altitudes until we receive a command
    unsigned long savedTime = millis();
    while (allApogeeFiredComplete && allMainFiredComplete)
    {
      // check if we have a command on the serial port
      if (readCommand(commandbuffer))
      {
        // any command re-arms the altimeter
        resetFlight();
        interpretCommandBuffer(commandbuffer);
        // the command has been executed, do not execute it a second time
        return;
      }

      // beep last altitude every 10 seconds
      if ((millis() - savedTime) > 10000) {
        beginBeepSeq();

        if (config.beepingMode == 0)
          beepAltitude(apogeeAltitude * FEET_IN_METER);
        else
          beepAltitudeNew(apogeeAltitude * FEET_IN_METER);
        beginBeepSeq();

        if (config.beepingMode == 0)
          beepAltitude(mainAltitude * FEET_IN_METER);
        else
          beepAltitudeNew(mainAltitude * FEET_IN_METER);

        savedTime = millis();
      }
    }
  }

  if (readCommand(commandbuffer))
    interpretCommandBuffer(commandbuffer);
}

/*
   This interprets menu commands. This can be used in the command line or
   this is used by the Android console

   Commands are as follow:
   a  get all flight data (not implemented)
   b  get altimeter config
   c  toggle continuity on and off (not implemented)
   d  reset alti config
   e  erase all saved flights (not implemented)
   f  fast reading on
   g  fast reading off
   h  hello. Does not do much
   i  exit continuity mode
   k  followed by a number turn on or off the selected output
   l  list all flights (not implemented)
   m  followed by a number turn main loop on/off. if number is 1 then
      main loop in on else turn it off
   n  return the number of recorded flights (not implemented)
   o  send test frame
   p  write one altimeter config parameter
   q  save the config in the EEPROM
   r  followed by a number which is the flight number (not implemented)
   s  write altimeter config (not implemented)
   t  reset alti config
   w  start or stop recording (not implemented)
   y  followed by a number turn telemetry on/off. if number is 1 then
      telemetry in on else turn it off
*/
void interpretCommandBuffer(char *commandbuffer) {
  SerialCom.println((char*)commandbuffer);

  // get all flight data
  if (commandbuffer[0] == 'a')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // get altimeter config
  else if (commandbuffer[0] == 'b')
  {
    SerialCom.print(F("$start;\n"));

    printAltiConfig();

    SerialCom.print(F("$end;\n"));
  }
  // toggle continuity on and off
  else if (commandbuffer[0] == 'c')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // reset alti config
  else if (commandbuffer[0] == 'd')
  {
    defaultConfig();
    writeConfigStruc();
    readAltiConfig();
    initAlti() ;
  }
  // this will erase all flight
  else if (commandbuffer[0] == 'e')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // FastReading
  else if (commandbuffer[0] == 'f')
  {
    FastReading = true;
    SerialCom.print(F("$OK;\n"));
  }
  // FastReading off
  else if (commandbuffer[0] == 'g')
  {
    FastReading = false;
    SerialCom.print(F("$OK;\n"));
  }
  // hello
  else if (commandbuffer[0] == 'h')
  {
    SerialCom.print(F("$OK;\n"));
  }
  // turn on or off the selected output
  else if (commandbuffer[0] == 'k')
  {
    char temp[2];
    boolean fire = true;

    temp[0] = commandbuffer[1];
    temp[1] = '\0';
    if (commandbuffer[2] == 'F')
      fire = false;

    if (atol(temp) > -1)
    {
      switch (atoi(temp))
      {
        case 1:
          fireOutput(pyroOut1, fire);
          break;
        case 2:
          fireOutput(pyroOut2, fire);
          break;
        case 3:
          fireOutput(pyroOut3, fire);
          break;
        case 4:
          fireOutput(pyroOut4, fire);
          break;
      }
    }
  }
  // list all flights
  else if (commandbuffer[0] == 'l')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // main loop on/off
  else if (commandbuffer[0] == 'm')
  {
    if (commandbuffer[1] == '1') {
#ifdef SERIAL_DEBUG
      SerialCom.print(F("main Loop enabled\n"));
#endif
      FastReading = false;
    }
    else {
#ifdef SERIAL_DEBUG
      SerialCom.print(F("main loop disabled\n"));
#endif
      FastReading = true;
    }
    SerialCom.print(F("$OK;\n"));
  }
  // number of flights
  else if (commandbuffer[0] == 'n')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // send test frame
  else if (commandbuffer[0] == 'o')
  {
    SerialCom.print(F("$start;\n"));
    sendTestTram();
    SerialCom.print(F("$end;\n"));
  }
  // write one altimeter config parameter
  else if (commandbuffer[0] == 'p')
  {
    if (writeAltiConfigV2(commandbuffer)) {
      SerialCom.print(F("$OK;\n"));
    }
    else
      SerialCom.print(F("$KO;\n"));
  }
  // save the config
  else if (commandbuffer[0] == 'q')
  {
    writeConfigStruc();
    readAltiConfig();
    initAlti();
    SerialCom.print(F("$OK;\n"));
  }
  // this will read one flight
  else if (commandbuffer[0] == 'r')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // write altimeter config (replaced by the p command)
  else if (commandbuffer[0] == 's')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // start or stop recording
  else if (commandbuffer[0] == 'w')
  {
    SerialCom.println(F("Not implemented \n"));
  }
  // telemetry on/off
  else if (commandbuffer[0] == 'y')
  {
    if (commandbuffer[1] == '1') {
      SerialCom.print(F("Telemetry enabled\n"));
      telemetryEnable = true;
    }
    else {
      SerialCom.print(F("Telemetry disabled\n"));
      telemetryEnable = false;
    }
    SerialCom.print(F("$OK;\n"));
  }
  // reset config
  else if (commandbuffer[0] == 't')
  {
    defaultConfig();
    writeConfigStruc();
    SerialCom.print(F("config reseted\n"));
  }
  else if (commandbuffer[0] == 'i')
  {
    // exit continuity mode
  }
  else if (commandbuffer[0] == ' ')
  {
    SerialCom.print(F("$K0;\n"));
  }
  else
  {
    SerialCom.print(F("$UNKNOWN;"));
    SerialCom.println(commandbuffer[0]);
  }
}

/*
   resetFlight()
   Re-arm the altimeter after a flight: re-initialise all the flight related
   variables, move the servos back to their off position and measure the
   ground level again (the rocket is usually not where it was launched from,
   so the former ground reference could trigger a false lift off).
*/
void resetFlight() {
  allApogeeFiredComplete  = false;
  allMainFiredComplete = false;
  allTimerFiredComplete = false;
  allLiftOffFiredComplete = false;
  allLandingFiredComplete = false;
  allAltitudeFiredComplete = false;
  liftOff = false;
  Output1Fired = false;
  Output2Fired = false;
  Output3Fired = false;
  Output4Fired = false;

  apogeeAltitude = 0;
  mainAltitude = 0;
  lastAltitude = 0;
  measures = getApogeeMeasures();

  // move all servos back to their off position, ready for the next flight
  fireOutput(pyroOut1, false);
  fireOutput(pyroOut2, false);
  fireOutput(pyroOut3, false);
  fireOutput(pyroOut4, false);

  // new ground reference
  initialAltitude = measureGroundAltitude();
}

/*
   fireOutput(int pin, boolean On)
   Move the servo connected to pin to its on or off position
*/
void fireOutput(int pin, boolean On) {

  int angle;
  if (config.servoOnOff == 0) {
    if (pyroOut1 == pin) {
      if (On)
        angle = config.servo1OnPos;
      else
        angle = config.servo1OffPos;
      Servo1.write(angle);
    }
    else if (pyroOut2 == pin) {
      if (On)
        angle = config.servo2OnPos;
      else
        angle = config.servo2OffPos;
      Servo2.write(angle);
    }
    else if (pyroOut3 == pin) {
      if (On)
        angle = config.servo3OnPos;
      else
        angle = config.servo3OffPos;
      Servo3.write(angle);
    }
    else if (pyroOut4 == pin) {
      if (On)
        angle = config.servo4OnPos;
      else
        angle = config.servo4OffPos;
      Servo4.write(angle);
    }
  }
  else {
    if (On)
      angle = 1000;
    else
      angle = 2000;

    if (pyroOut1 == pin) {
      Servo1.writeMicroseconds(angle);
    } else if (pyroOut2 == pin) {
      Servo2.writeMicroseconds(angle);
    } else if (pyroOut3 == pin) {
      Servo3.writeMicroseconds(angle);
    } else if (pyroOut4 == pin) {
      Servo4.writeMicroseconds(angle);
    }
  }
}

/*
   sendTestTram()
   Send the test frame used by the console to check the connection
*/
void sendTestTram() {
  frameBegin();
  framePrint(F("testTrame,"));
  framePrint(F("Bear altimeters are the best!!!!,"));
  frameEnd();
}
