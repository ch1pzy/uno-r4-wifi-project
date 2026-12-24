// Old Serial input control menu

//Serial.println("Enter a letter with an optional number (0-180) to control the robot (ex: t30)");
//  Serial.println("m - Enable/Disable Both Motors to Default Speed");        //Boolean             ^
//  Serial.println("f - Feed the ball");                                      //Boolean             ^
//  Serial.println("s - Enable/Disable Horizontal Sweep");                    //Boolean             ^
//  Serial.println("s - Enable/Disable Vertical Sweep");                      //Boolean             ^
//  Serial.println("t# - Set top motor speed");   Direction                            //Range 0-180         ^
//  Serial.println("b# - Set bottom motor speed");  Direction                           //Range 0-180         ^
//                      Dual Motor speed (as both motors should always be the same speed, only directions change
//                      

//  Serial.println("h# - Set horizontal servo position");                     //Range 0-180         ^
//  Serial.println("v# - Set horizontal range - min");                        //Range 0-180         ^
//  Serial.println("v# - Set horizontal range - max");                        //Range 0-180         ^
//  Serial.println("v# - Set vertical servo position");                       //Range 0-180         ^
//  Serial.println("v# - Set vertical range - min");                          //Range 0-180         ^
//  Serial.println("v# - Set vertical range - max");                          //Range 0-180         ^
//  Serial.println("r# - Set rotation servo position");                       //Range 0-160         ^


// setScreen(MenuScreen *&screen) // menu.setScreen(mainScreen);

#include <Arduino.h>
#include <stdint.h>
#include "board_config.h"
#include "tt_types.h"
#include "spsc_ring_buffer.h"
#include "hal_interfaces.h"
#include "command_bus.h"
// #include <Servo.h> 
#include <ESC.h>
#include <Adafruit_PWMServoDriver.h>
#include "Sweeper.h"
#include <ItemWidget.h>
#include <ItemSubMenu.h>
#include <ItemBack.h>
#include <LcdMenu.h>
#include <MenuScreen.h>
#include <display/LiquidCrystal_I2CAdapter.h>
#include <SimpleRotary.h>
#include <input/SimpleRotaryAdapter.h>
#include <renderer/CharacterDisplayRenderer.h>
#include <widget/WidgetBool.h>
#include <widget/WidgetList.h>
#include <widget/WidgetRange.h>

#define LCD_I2C_ADDR                        0x24
#define PWM_I2C_ADDR                        0x40
#define DIR_PIN                             7
#define STEP_PIN                            6
#define ENCODER_PIN_A                       9
#define ENCODER_PIN_B                       10
#define ENCODER_PIN_SW                      11
#define TOPMOTPIN                           13
#define BOTMOTPIN                           12
#define IR_RECV_PIN                         8

#define LCD_ROWS                            2
#define LCD_COLS                            16
#define USMIN                               1000  // Map these???   // This is the rounded 'minimum' microsecond length based on the minimum pulse of 150
#define USMAX                               2000  // Map these???   // This is the rounded 'maximum' microsecond length based on the maximum pulse of 600
#define PULSEMIN                            150
#define PULSEMAX                            600
#define SERVO_FREQ                          50                      // Analog servos run at ~50 Hz updates
#define SPEED_MIN                           (1040)                  // Set the Minimum Speed in microseconds
#define SPEED_MAX                           (1968)                  // Set the Minimum Speed in microseconds
#define DEF_MOTOR_BIDIRECTION               1500                    //NA


static const char* spin[] = {
                                            "Topspin", 
                                            "backspin", 
                                            "Left-side spin", 
                                            "left-side topspin", 
                                            "left-side backspin", 
                                            "right-side spin", 
                                            "right-side topspin", 
                                            "right-side backspin", 
                                            "no spin (straight)"
};
static const char* speed[] = {
                                            "High", 
                                            "Medium", 
                                            "Low"
};
static const char* drill[] = {
                                            "Fixed Mode", 
                                            "Random Mode", 
                                            "2 Point Mode"
};
static const uint8_t SPIN_COUNT = sizeof(spin) / sizeof(drill[0]);
static const uint8_t SPEED_COUNT = sizeof(speed) / sizeof(speed[0]);
static const uint8_t DRILL_COUNT = sizeof(drill) / sizeof(drill[0]);

Adafruit_PWMServoDriver pwm(PWM_I2C_ADDR);
// BlHeli_BiDirectional Mode 
ESC escTop (TOPMOTPIN, SPEED_MIN, SPEED_MAX, 1500);                 // ESC_Name (ESC PIN, Minimum Value, Maximum Value, Default Speed, Arm Value)
ESC escBottom (BOTMOTPIN, SPEED_MIN, SPEED_MAX, 1500);                 // ESC_Name (ESC PIN, Minimum Value, Maximum Value, Default Speed, Arm Value)
//      void arm(void);
//		void stop(void);
//		void speed(int ESC_val);

char                strbuf2[200];
bool                DEBUG                   = true;
int                 topMotPos               = 0;
bool                topMotDir               = 0;                        // 0 = Normal 1 = Reversed
int                 botMotPos               = 0;
bool                BotMotDir               = 0;                        // 0 = Normal 1 = Reversed
int                 MotPos                  = 0;

bool                MotorsRunning           = false;
bool                stepperEnabled          = false;                    // New control flag for stepper
// Define Stepper motor
const int           stepsPerRevolution      = 200;
unsigned long       lastStepTime            = 0;
const unsigned long stepInterval            = 2000;                     // microseconds between steps
int                 currentStep             = 0;
bool                stepperRunning          = false;


struct ServoConfig {
    char            name[11];                   // Gate NickName
    const int       Pin;
    int             Centrepoint;
    int             MinTravel;
    int             MinDegrees;
    int             MaxTravel;
    int             MaxDegrees;
    int             UpdateRate;
    bool            SweepEnabled;
    int             CurrentSelection;
    Sweeper         Sweep;

// Constructor to initialize all members including CurrentSensor
    ServoConfig(char* n, int pin, int c, int min, int mind, int max, int maxd, int u) :
        Pin(pin),
        Centrepoint(c),
        MinTravel(min),
        MinDegrees(mind),
        MaxTravel(max),
        MaxDegrees(maxd),
        UpdateRate(u),
        SweepEnabled(false),
        CurrentSelection(c),
        Sweep(&pwm, pin, c, min, max, u)
    {
        strncpy(name, n, sizeof(name) - 1);
        name[sizeof(name) - 1] = '\0';  // Ensure null termination
    }
};

ServoConfig Servos[4] = {
// Name,         Pin, Centre, Min, MinDeg,Max,MaxDeg,updateRate - Side to Side Speed / 180
    {"Feed",        5,  375, 150, 0, 600, 180,  4},   // 600ms        // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"H Sweep",     2,  363, 150, 0, 543, 45,   277}, // 50000ms      // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"V Sweep",     3,  380, 280, 0, 513, 42,   600},                 // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"Rotation",    4,  366, 150, 0, 586, 180,  600}                  // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
};

/*
ServoConfig Servos[4] = {
// Name,         Pin, Centre, Min,   Max, updateRate - Side to Side Speed / 180
    {"Feed",        5,  1500, 1000,  2000, 4},   // 600ms        // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"H Sweep",     2,  1475, 1000,  1875, 277}, // 50000ms      // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"V Sweep",     3,  1512, 1291,  1807, 600},                 // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
    {"Rotation",    4,  1480, 1000,  1969, 600}                  // Need to transfer these from microsecond length based on the minimum pulse of 150 / maximum pulse of 600
};
*/

void RunMotors();
void MotorSpeed(int throttle);
void BallFeed();
void Sweep(int servo);
void ServoPos(int servo, int Position);
void TopMotor(int throttle);
void BottomMotor(int throttle);
void UpdatePulseRange(int item, int min, int max);
void StartDrill();
void StepperAgitator();
extern MenuScreen* settingsScreen;
extern MenuScreen* positionScreen;
extern MenuScreen* drillScreen;




MENU_SCREEN(
    mainScreen,
    mainItems,
   ITEM_WIDGET(
        "Run Motors",
        [](const bool value) { RunMotors(); },
        WIDGET_BOOL(MotorsRunning, "Yes", "No", "%s")
    ),
    // These 2 should be linked together as one & the same
    ITEM_WIDGET(
        "Feed Ball",
        [](const bool value) { BallFeed(); },
        WIDGET_BOOL(Servos[0].SweepEnabled, "Yes", "No", "%s")
    ),
    ITEM_WIDGET(
        "Motor Speed",
        [](int Position) { MotorSpeed(Position); },
        WIDGET_RANGE(MotPos, 1, 0, 100, "%d", 1)
    ),
    ITEM_WIDGET(
        "Spin/Rot. Pos.",
        [](int Position) { ServoPos(3, Position); },
        WIDGET_RANGE(Servos[3].CurrentSelection, 1, Servos[3].MinDegrees, Servos[3].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "Horizontal Pos.",
        [](int Position) { ServoPos(1, Position); },
        WIDGET_RANGE(Servos[1].CurrentSelection, 1, Servos[1].MinDegrees, Servos[1].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "Vertical Pos.",
        [](int Position) { ServoPos(2, Position); },
        WIDGET_RANGE(Servos[2].CurrentSelection, 1, Servos[2].MinDegrees, Servos[2].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "L-R Limits",
        [](int NewMin, int NewMax) { UpdatePulseRange(1, NewMin, NewMax); },
        WIDGET_RANGE(Servos[1].MinTravel, 1, PULSEMIN, PULSEMAX, "L:%d", 0),    
        WIDGET_RANGE(Servos[1].MaxTravel, 1, PULSEMIN, PULSEMAX, ":R:%d", 0)
    ),    
    ITEM_WIDGET(
        "U-D Limits",
        [](int NewMin, int NewMax) { UpdatePulseRange(2, NewMin, NewMax); },
        WIDGET_RANGE(Servos[2].MinTravel, 1, PULSEMIN, PULSEMAX, "U:%d", 0),    
        WIDGET_RANGE(Servos[2].MaxTravel, 1, PULSEMIN, PULSEMAX, ":D:%d", 0)
    )/*,
     ITEM_SUBMENU(
        "Start Drill", 
        drillScreen),
    ITEM_SUBMENU(
        "Fixed Positions", 
        positionScreen),
    ITEM_SUBMENU(
        "Limit Settings", 
        settingsScreen)*/
);/*
MENU_SCREEN(
    positionScreen, 
    positionItems,
     ITEM_WIDGET(
        "Motor Speed",
        [](int Position) { MotorSpeed(Position); },
        WIDGET_RANGE(MotPos, 1, 0, 100, "%d", 1)
    ),
    ITEM_WIDGET(
        "Spin/Rot. Pos.",
        [](int Position) { ServoPos(3, Position); },
        WIDGET_RANGE(Servos[3].CurrentSelection, 1, Servos[3].MinDegrees, Servos[3].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "Horizontal Pos.",
        [](int Position) { ServoPos(1, Position); },
        WIDGET_RANGE(Servos[1].CurrentSelection, 1, Servos[1].MinDegrees, Servos[1].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "Vertical Pos.",
        [](int Position) { ServoPos(2, Position); },
        WIDGET_RANGE(Servos[2].CurrentSelection, 1, Servos[2].MinDegrees, Servos[2].MaxDegrees, "%d", 1)
    ),
    ITEM_WIDGET(
        "Vert Sweep",
        [](const bool value) { Sweep(2); },
        WIDGET_BOOL(Servos[2].SweepEnabled, "Yes", "No", "%s")
    )
    ITEM_WIDGET(
        "L-R Sweep",
        [](const bool value) { Sweep(1); },
        WIDGET_BOOL(Servos[1].SweepEnabled, "Yes", "No", "%s")
    ),
);
MENU_SCREEN(
    settingsScreen, 
    settingsItems,
    ITEM_WIDGET(
        "L-R Limits",
        [](int NewMin, int NewMax) { UpdatePulseRange(1, NewMin, NewMax); },
        WIDGET_RANGE(Servos[1].MinTravel, 1, PULSEMIN, PULSEMAX, "L:%d", 0),    
        WIDGET_RANGE(Servos[1].MaxTravel, 1, PULSEMIN, PULSEMAX, ":R:%d", 0)
    ),    
    ITEM_WIDGET(
        "U-D Limits",
        [](int NewMin, int NewMax) { UpdatePulseRange(2, NewMin, NewMax); },
        WIDGET_RANGE(Servos[2].MinTravel, 1, PULSEMIN, PULSEMAX, "U:%d", 0),    
        WIDGET_RANGE(Servos[2].MaxTravel, 1, PULSEMIN, PULSEMAX, ":D:%d", 0)
    ),
    ITEM_BACK()
);
MENU_SCREEN(
    drillScreen, 
    drillItems,
    ITEM_WIDGET(
        "Ball",
        [](const uint8_t drillSpin, const uint8_t drillSpeed) { },
        WIDGET_LIST(spin, SPIN_COUNT, 1, " %s ", 0, true),
        WIDGET_LIST(speed, SPEED_COUNT, 1, "Speed:%s ", 0, true)

    ),
    ITEM_WIDGET(
        "Drill to Run: ",
        [](const uint8_t drillSelection) { StartDrill(); }, //menu.setScreen(positionScreen); },
        WIDGET_LIST(drill, DRILL_COUNT, 0, "%s", 0, true)
    ),
    ITEM_BACK()
);*/

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
LiquidCrystal_I2CAdapter lcdAdapter(&lcd);
CharacterDisplayRenderer renderer(&lcdAdapter, LCD_COLS, LCD_ROWS);
LcdMenu menu(renderer);
SimpleRotary encoder(ENCODER_PIN_A, ENCODER_PIN_B, ENCODER_PIN_SW);
SimpleRotaryAdapter rotaryInput(&menu, &encoder);  // Rotary input adapter

void setup() 
{ 
    Serial.begin(9600);                   // Initialize serial and wait for port to openn
    delay(1500);                         // This delay gives the chance to wait for a Serial Monitor without blocking if none is found
    Serial.println("Setup Started");
    pwm.begin();
    Serial.println("PWM Started");
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(SERVO_FREQ);                                               // Analog servos run at ~50 Hz updates

    Serial.println("          Sweeper - Servo config, center, min, max");
    for (int i = 0; i < 4; i++ )  {
        Servos[ i ].Sweep.Attach();
        sprintf(strbuf2, "Attached Sweeper - Servo - %s , %d  , %d , %d", Servos[i].name, Servos[i].Centrepoint, Servos[i].MinTravel, Servos[i].MaxTravel);
        Serial.println(strbuf2);
    }
    // Declare pins as Outputs
	pinMode(STEP_PIN, OUTPUT);
	pinMode(DIR_PIN, OUTPUT);

    renderer.begin();
    menu.setScreen(mainScreen);
    Serial.println("Setup Complete");
}  

void loop() {  
    //Serial.println("Loopin");
    rotaryInput.observe();
    menu.poll();
    for (int i = 0; i < 4; i++ )  {
        if (Servos[i].SweepEnabled == true) {
            Servos[ i ].Sweep.Update();
            sprintf(strbuf2, "%s - Sweep Function executed", Servos[i].name);
            Serial.println(strbuf2);
        }
    }
    if (stepperEnabled) {
        StepperAgitator();
        if (DEBUG) {
            Serial.print("Stepper agitator executed");  
        }
    }  
}  
void StartDrill() {
    // use settings and variables broken out in functions asnd options/selections in "Positions" Menu Screen, as then when the drill is running you can display the combination of settings or change attributes of it whilst the drill is running
    // Need a stop / pause / resume option too
}
void UpdatePulseRange(int item, int min, int max) {
    Servos[item].Sweep.UpdatePulseRanges(min, max);// Once Servo Table updated to pulse lengths, then remove the maps from Limit Setting
    Servos[item].MinTravel = min;      
    Servos[item].MaxTravel = max;      
    sprintf(strbuf2, "Updated Range for %s new Minimum: %d - new maximum %d", Servos[item].name, min, max);
    Serial.println(strbuf2);
}
void RunMotors() {
    MotorsRunning = !MotorsRunning;                           // Toggle stepper state
    if (MotorsRunning) {
        Serial.println("Motors Running");
        escTop.arm();
        delay(15);
        escBottom.arm();
        delay(15);
        MotorSpeed(55); 
        //TopMotor(1550); 
        //BottomMotor(1550); 
    }
    else {
        Serial.println("Motors Stopped Running");
        escTop.stop();
        delay(15);
        escBottom.stop();
        delay(15);
    }
}
void MotorSpeed(int throttle) {
 Serial.println("MotorSpeed CHange");  
    escTop.speed(map(throttle,0,100, SPEED_MIN, SPEED_MAX)); 
    escBottom.speed(map(throttle,0,100, SPEED_MIN, SPEED_MAX));
    // Below Mappings should enable a more simple throttle declaration scheme and thus using the below mapping to translate to forward/reverse throttle commands for blHeli BiDirectional
    // map(throttle,0,100, DEF_MOTOR_BIDIRECTION, SPEED_MAX)            // Forward Direction
    // map(throttle,0,100, DEF_MOTOR_BIDIRECTION, SPEED_MIN)            // Reverse Direction
    MotPos = throttle;
    botMotPos = throttle;
    topMotPos = throttle;
}
void TopMotor(int throttle) {                                   // Run Top Motor
    topMotPos = throttle;
}
void BottomMotor(int throttle) {                                // Run Bottom Motor
    Serial.println("Bottom");
    topMotPos = throttle;
}
void BallFeed() {                                               // Begin ball feed
    Serial.println("Feeding");                                   // Toggle Feed State
    Servos[0].SweepEnabled = !Servos[0].SweepEnabled;
    stepperEnabled = !stepperEnabled;                           // Toggle stepper state
    if (Servos[0].SweepEnabled) {
        Serial.println("Feed Servo Enabled");
    } 
    else {
        Serial.println("Feed Servo Disabled");
    }
    if (stepperEnabled) {
        Serial.println("Agitator Stepper Enabled");
    }
    else {
        Serial.println("Agitator Stepper Disabled");
        stepperRunning = false;  // Make sure to stop any in-progress movement
        currentStep = 0;
    }
}          
void ServoPos(int servo, int Position) {                           // Move/Aim the Head Vertically
    sprintf(strbuf2, "Move %s to Position %d", Servos[servo].name, Position);
    Serial.println(strbuf2);
    Servos[servo].Sweep.Position(map(Position,Servos[servo].MinDegrees,Servos[servo].MaxDegrees, PULSEMIN, PULSEMAX));
    Servos[servo].CurrentSelection = Position;
} 
void Sweep(int servo) {                                        // Begin Horizontal Sweeping
    if (!Servos[servo].SweepEnabled) {
        sprintf(strbuf2, "Enable Sweep for %s", Servos[servo].name);
        Serial.println(strbuf2);
        Servos[servo].SweepEnabled = true;
    }
    else {
        sprintf(strbuf2, "Disable Sweep for %s", Servos[servo].name);
        Serial.println(strbuf2);
        Servos[servo].SweepEnabled = false;
    }  
}
void StepperAgitator() {
    if (!stepperEnabled) {
        return;  // Exit if stepper is not enabled
    }

    if (!stepperRunning) {
        // Initialize a new feed cycle
        digitalWrite(DIR_PIN, HIGH);  // Set direction clockwise
        currentStep = 0;
        stepperRunning = true;
        return;
    }

    unsigned long currentMicros = micros();
    
    if (currentStep >= stepsPerRevolution) {
        // We're done with the feed cycle
        stepperRunning = false;
        currentStep = 0;  // Reset for next time
        return;
    }

    if (currentMicros - lastStepTime >= stepInterval) {
        // Toggle the step pin
        if (digitalRead(STEP_PIN) == LOW) {
            digitalWrite(STEP_PIN, HIGH);
        } else {
            digitalWrite(STEP_PIN, LOW);
            currentStep++;
        }
        lastStepTime = currentMicros;
    }
}

