#include "Sweeper.h"
#include <Arduino.h>
#include <string.h>
#include <Adafruit_PWMServoDriver.h>

extern boolean DEBUG;

Sweeper::Sweeper(Adafruit_PWMServoDriver* pwmDriver, 
                int servoNumber,
                int SERVO_DEF, 
                int SERVO_PULSE_ZERO, 
                int SERVO_PULSE_180, 
                int interval)                 // THis value is what effectively slows or speeds up the servo movement
{
    pwm = pwmDriver;
    servoNum = servoNumber;
    updateInterval = interval;
    increment = 1;                            // SHould this be parsed in as a param for an additional mechanism to speed / slow movement???
    _pin = servoNumber;  // store servo number instead of pin
    _SERVO_DEF = SERVO_DEF;
    _SERVO_PULSE_ZERO = SERVO_PULSE_ZERO;
    _SERVO_PULSE_180 = SERVO_PULSE_180;
}
      
void Sweeper::Attach()
{
    // Set to default position
    pwm->setPWM(servoNum, 0, _SERVO_DEF);
}
      
void Sweeper::Detach()
{
    // Turn off the PWM signal
    pwm->setPWM(servoNum, 0, 0);
}
      
void Sweeper::Update()
{
    if((millis() - lastUpdate) > updateInterval)  // time to update
    {
        lastUpdate = millis();
        pos += increment;
        
        // Map position (0-180) to pulse length
        int pulseLen = map(pos, 0, 180, _SERVO_PULSE_ZERO, _SERVO_PULSE_180);
        pwm->setPWM(servoNum, 0, pulseLen);

        if (DEBUG) {
            Serial.print("Servo #");
            Serial.print(servoNum);
            Serial.print(" - Updated Pos: ");
            Serial.println(pos);
        }
        
        if ((pos >= 180) || (pos <= 0)) // end of sweep
        {
            // reverse direction
            increment = -increment;
        }
    }
}

void Sweeper::Position(int Abspos)
{
    _Abspos = Abspos;
    int pulseLen = map(_Abspos, 0, 180, _SERVO_PULSE_ZERO, _SERVO_PULSE_180);
    pwm->setPWM(servoNum, 0, pulseLen);
}

void Sweeper::UpdatePulseRanges(int newPulseZero, int newPulse180)
{
    _SERVO_PULSE_ZERO = newPulseZero;
    _SERVO_PULSE_180 = newPulse180;
    
    // Update current position with new ranges if servo is at a position
    if (_Abspos >= 0) {
        Position(_Abspos);  // Reapply current position with new ranges
    }
}

