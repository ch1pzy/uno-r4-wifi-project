#ifndef SWEEPER_H
#define SWEEPER_H
#include "Arduino.h"
#include <stdarg.h>
#include <Adafruit_PWMServoDriver.h>

class Sweeper
{
  Adafruit_PWMServoDriver* pwm;  // pointer to PWM driver
  int servoNum;              // servo number on PWM board
  int pos;                       // current servo position 
  int increment;                 // increment to move for each interval
  int updateInterval;            // interval between updates
  unsigned long lastUpdate;      // last update of position
  int _Abspos;                  // Absolute Servo Position
  int _pin;                     // servo number (replaces pin)
  int _SERVO_DEF;               // Servo Center 
  int _SERVO_PULSE_ZERO;        // Servo Endpoints
  int _SERVO_PULSE_180;         // Servo Endpoints
     
public: 
  // Modified constructor to take PWM driver pointer
  Sweeper(Adafruit_PWMServoDriver* pwmDriver, 
          int servoNumber, 
          int SERVO_DEF, 
          int SERVO_PULSE_ZERO, 
          int SERVO_PULSE_180, 
          int interval);
  void Attach();    
  void Detach();
  void Update();
  void Position(int Abspos);
  void UpdatePulseRanges(int newPulseZero, int newPulse180);
};
    
#endif