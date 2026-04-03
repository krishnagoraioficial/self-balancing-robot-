/*
* Team Id: 2183
* Author List: Krishna Gorai, Rahul Mahato, Uma Sankar Mahato
* Filename: eYRC-KB#2183_Task6_Original_Configuration.ino
* Theme: KrishiBalancer
* Functions: rotateMotor, handleBluetooth, handleArmSequence, setup, loop
* Global Variables: mpu, encLeft, encRight, servo1, servo2, gripOpen, gripClose, armUp, armDown, currentArmPos, acceleration, pitchAngle, pitchSetpoint, pitchOutput, PITCH_KP, PITCH_KI, PITCH_KD, pitchPID, speedInput, speedSetpoint, speedOutput, SPEED_KP, SPEED_KI, SPEED_KD, speedPID, lastEncL, lastEncR, lastSpeedTime, turnPWM, targetSpeed, sequenceState, sequenceTimer, sequenceType, SEQUENCE_DELAY
* References: eYRC Task-6 Original Configuration Rulebook
*/

#include <Wire.h>           // I2C bus for sensors (MPU6050 uses this)
#include <MPU6050_light.h>  // MPU6050 IMU library (gives angle & gyro data)
#include <PID_v1.h>         // PID control library (used for balance + speed)
#include <Encoder.h>        // Encoder library for wheel position/speed
#include <Servo.h>          // Servo control for arm and gripper

/* ----------MPU ----------*/
// Variable Name: mpu - MPU6050 IMU object, used to read gyro/acc and give tilt angles
MPU6050 mpu(Wire);  

/* ---------- ENCODERS --------- */
// Variable Name: encLeft - Left wheel encoder object connected to pins 7 and 8
Encoder encLeft(7, 8);   
// Variable Name: encRight - Right wheel encoder object connected to pins 2 and 3
Encoder encRight(2, 3);  

/* ========== SERVOS & BUZZER ========== */
// Variable Name: servo1 - Arm servo object, moves arm up/down
Servo servo1;  
// Variable Name: servo2 - Gripper servo object, opens and closes the gripper
Servo servo2; 

// Variable Name: SERVO1_PIN - Pin connected to arm servo
#define SERVO1_PIN 11
// Variable Name: SERVO2_PIN - Pin connected to gripper servo
#define SERVO2_PIN 10
// Variable Name: BUZZER_PIN - Pin connected to buzzer for sound indication
#define BUZZER_PIN A1  

// Variable Name: gripOpen - Angle for open gripper state
int gripOpen = 0;
// Variable Name: gripClose - Angle for closed gripper state
int gripClose = 50;
// Variable Name: armUp - Angle for raised arm state
int armUp = 55;
// Variable Name: armDown - Angle for lowered arm state
int armDown = 5;

// Variable Name: currentArmPos - Tracks the current position of the Arm servo
int currentArmPos = armUp;

/* ========== MOTOR PINS ========== */
// Variable Name: ENA - PWM pin for left motor speed control 
#define ENA 6   
// Variable Name: IN1 - Direction control pin 1 for left motor 
#define IN1 A2  
// Variable Name: IN2 - Direction control pin 2 for left motor
#define IN2 A3

// Variable Name: ENB - PWM pin for right motor speed control
#define ENB 5  
// Variable Name: IN3 - Direction control pin 1 for right motor
#define IN3 9  
// Variable Name: IN4 - Direction control pin 2 for right motor
#define IN4 4

/* ========== CONSTANTS ========== */
// Variable Name: MOTOR_DEADBAND - Minimum PWM value to overcome motor friction
#define MOTOR_DEADBAND 8
// Variable Name: PID_MIN_LIMIT - Minimum output constraint for PID calculations
#define PID_MIN_LIMIT -255
// Variable Name: PID_MAX_LIMIT - Maximum output constraint for PID calculations
#define PID_MAX_LIMIT 255

// ----------- FIXED TILT LIMIT FOR OBSTACLES ------------
// Variable Name: MAX_TILT_FROM_SPEED - Maximum allowable tilt angle adjustment
#define MAX_TILT_FROM_SPEED 12
// Variable Name: FALL_ANGLE - Angle threshold to trigger emergency motor stop
#define FALL_ANGLE 35

// Variable Name: MOVE_SPEED_TARGET - Default target speed for forward/backward movement
#define MOVE_SPEED_TARGET 95  
// Variable Name: TURN_SPEED - PWM contribution offset for turning left or right
#define TURN_SPEED 20         

// Variable Name: acceleration - Smooth acceleration multiplier; lower equals smoother transitions
double acceleration = 2.3;

/* ========== PIDs ========== */
// Variable Name: pitchAngle - Current tilt angle measured from MPU
double pitchAngle = 0;
// Variable Name: pitchSetpoint - Natural balance point of the robot (target angle)
double pitchSetpoint = -0.729;  
// Variable Name: pitchOutput - Computed output from the pitch PID controller
double pitchOutput = 0;

// Inner PID (Balance)
double PITCH_KP = 45.50;
double PITCH_KI = 0.040;
double PITCH_KD = 1.3400;
PID pitchPID(&pitchAngle, &pitchOutput, &pitchSetpoint, PITCH_KP, PITCH_KI, PITCH_KD, DIRECT);

// Outer PID (Speed)
double speedInput = 0;
double speedSetpoint = 0;
double speedOutput = 0;

// Speed PID tuned to be gentler and push small obstacles
double SPEED_KP = 0.045;
double SPEED_KI = 0.008;
double SPEED_KD = 0.001;
PID speedPID(&speedInput, &speedOutput, &speedSetpoint, SPEED_KP, SPEED_KI, SPEED_KD, DIRECT);

/* ========== VARIABLES ========== */
long lastEncL = 0;
long lastEncR = 0;
unsigned long lastSpeedTime = 0;
// Variable Name: turnPWM - Differential PWM applied to motors to execute a turn
float turnPWM = 0;
// Variable Name: targetSpeed - Commanded base speed received from bluetooth
float targetSpeed = 0;  

/* ========== ARM SEQUENCE VARIABLES ========== */
// Variable Name: sequenceState - Tracks the current step in the active arm sequence
int sequenceState = 0;
// Variable Name: sequenceTimer - Non-blocking timer reference for sequence delays
unsigned long sequenceTimer = 0;
// Variable Name: sequenceType - Defines the active sequence (1 = Keep, 2 = Grab)
int sequenceType = 0;
// Variable Name: SEQUENCE_DELAY - Milliseconds to wait between arm sequence steps
const int SEQUENCE_DELAY = 300;

/* -------------------------- MOTOR CONTROL ------------------------------- */

/*
* Function Name: rotateMotor
* Input: left -> integer value for left motor PWM (-255 to 255)
         right -> integer value for right motor PWM (-255 to 255)
* Output: None
* Logic: Checks if input is within deadband; if so, sets to 0. Constrains input 
         values between -255 and 255. Sets the direction pins based on the sign 
         of the input, and writes the absolute value of the input to the PWM pins.
* Example Call: rotateMotor(100, -100);
*/
void rotateMotor(int left, int right) {
  if (abs(left) < MOTOR_DEADBAND) left = 0;
  if (abs(right) < MOTOR_DEADBAND) right = 0;

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  // set directions: HIGH/LOW on direction pins
  digitalWrite(IN1, left >= 0);
  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right < 0);
  digitalWrite(IN4, right >= 0);

  // write PWM speed (absolute value)
  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
}

/* --------------------------------------------       BLUETOOTH       ---------------------------------------------- */

/*
* Function Name: handleBluetooth
* Input: None
* Output: None
* Logic: Checks if data is available on Serial. Reads the character command and 
         executes actions based on the character for movement, arm sequences, 
         manual arm positioning, gripper control, and buzzer toggling.
* Example Call: handleBluetooth();
*/
void handleBluetooth() {
  if (Serial.available() > 0) {
    char data = Serial.read();

    if (data != 'v') tone(BUZZER_PIN, 3000, 10);

    switch (data) {
      case 'F':
        targetSpeed = MOVE_SPEED_TARGET;
        Serial.println("Fwd");
        break;
      case 'B':
        targetSpeed = -MOVE_SPEED_TARGET;
        Serial.println("Back");
        break;
      case 'L':
        turnPWM = TURN_SPEED;   // positive turn => left motor boosted
        Serial.println("Left");
        break;
      case 'R':
        turnPWM = -TURN_SPEED;     // negative turn => right motor boosted
        Serial.println("Right");
        break;
      case 'O':
        targetSpeed = 0;
        turnPWM = 0;
        Serial.println("Stop");
        break;

      // -----------------------    ARM CONTROLS     -----------------------------------

      case 'K':  // Keep the object (Down open Up)
        sequenceType = 1;
        sequenceState = 1;
        currentArmPos = armDown;
        servo1.write(currentArmPos);
        sequenceTimer = millis();
        Serial.println("Seq: Keep");
        break;

      case 'G':  // Grab the object (Down close Up)
        sequenceType = 2;
        sequenceState = 1;
        currentArmPos = armDown;
        servo1.write(currentArmPos);
        sequenceTimer = millis();
        Serial.println("Seq: Grab");
        break;

      case 'U':  // manual arm Up by 5 degree
        currentArmPos += 5;
        if (currentArmPos > 180) currentArmPos = 180;
        servo1.write(currentArmPos);
        Serial.println("Arm +5");
        break;

      case 'D':  // manual arm Down by 5 degree
        currentArmPos -= 5;
        if (currentArmPos < 0) currentArmPos = 0;
        servo1.write(currentArmPos);
        Serial.println("Arm -5");
        break;

      case 'H':
        servo2.write(gripClose);
        Serial.println("Close");
        break;
      case 'E':
        servo2.write(gripOpen);
        Serial.println("Open");
        break;

      case 'V': tone(BUZZER_PIN, 2000); break;  // Buzzer on
      case 'v': noTone(BUZZER_PIN); break;      // Buzzer off
    }
  }
}

/* ========== SEQUENCE MANAGER ========== */

/*
* Function Name: handleArmSequence
* Input: None
* Output: None
* Logic: Handles non-blocking timed sequences for the arm using millis(). Checks 
         if sequenceState is active. If SEQUENCE_DELAY has passed, it progresses 
         through the sequence states to operate the gripper and return the arm.
* Example Call: handleArmSequence();
*/
void handleArmSequence() {
  if (sequenceState == 0) return;  // nothing to do

  if (millis() - sequenceTimer > SEQUENCE_DELAY) {
    if (sequenceState == 1) {
      // step 1: open or close grip depending on type
      if (sequenceType == 1) servo2.write(gripOpen);
      else if (sequenceType == 2) servo2.write(gripClose);
      sequenceState = 2;
      sequenceTimer = millis();
    } else if (sequenceState == 2) {
      // step 2: raise the arm
      currentArmPos = armUp;
      servo1.write(currentArmPos);
      sequenceState = 0;  // done
    }
  }
}

/* ================= SETUP =================== */

/*
* Function Name: setup
* Input: None
* Output: None
* Logic: Initializes Serial communication, configures pin modes, attaches servos, 
         sets initial safety positions (Arm UP + Gripper CLOSED), initializes 
         I2C/MPU6050 with offsets, and configures PID controllers.
* Example Call: Called automatically by the Operating System
*/
void setup() {
  Serial.begin(9600);
  
  // pin modes for motor driver and buzzer
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);

  // attach servos and move to starting positions
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  
  // Initial State changed to Arm UP + Gripper CLOSED for safety
  servo1.write(currentArmPos); // Will now be armUp
  servo2.write(gripClose);     
  
  rotateMotor(0, 0);

  Wire.begin();
  mpu.begin();
  delay(100);

  // fine offsets for MPU to reduce drift (tuned values)
  mpu.setGyroOffsets(-1.06, -1.99, -1.14);
  mpu.setAccOffsets(0.025, 0.025, -0.02);

  // PID setup for balance
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetSampleTime(4);
  pitchPID.SetMode(AUTOMATIC);

  // speed PID affects tilt setpoint (outer loop)
  speedPID.SetOutputLimits(-MAX_TILT_FROM_SPEED, MAX_TILT_FROM_SPEED);
  speedPID.SetSampleTime(40);
  speedPID.SetMode(AUTOMATIC);

  lastSpeedTime = millis();
}

/* ====================  LOOP =============== */

/*
* Function Name: loop
* Input: None
* Output: None
* Logic: Processes bluetooth commands and servo sequences. Reads MPU pitch angle 
         and checks for fall condition to cut motors. Executes an outer Speed PID 
         loop every 40ms to adjust target tilt, and an inner Pitch PID loop to 
         maintain balance. Mixes pitch output and turn offsets to drive motors.
* Example Call: Called automatically by the Operating System
*/
void loop() {
  handleBluetooth();    // read commands
  handleArmSequence();  // run any servo sequences

  // update the IMU and read pitch (tilt forward/back)
  mpu.update();
  pitchAngle = mpu.getAngleY();
  
  // emergency stop if robot falls
  if (abs(pitchAngle) > FALL_ANGLE) {
    rotateMotor(0, 0);  // cut motors
    targetSpeed = 0;
    speedSetpoint = 0;
    turnPWM = 0;
    noTone(BUZZER_PIN);
    
    // briefly reset PIDs to avoid windup
    pitchPID.SetMode(MANUAL);
    speedPID.SetMode(MANUAL);
    pitchPID.SetMode(AUTOMATIC);
    speedPID.SetMode(AUTOMATIC);
    return;  // skip rest of loop this cycle
  }

  unsigned long now = millis();
  
  // speed loop runs every ~40 ms
  if (now - lastSpeedTime >= 40) {
    long encL = encLeft.read();
    long encR = encRight.read();
    long dL = encL - lastEncL;
    long dR = encR - lastEncR;
    lastEncL = encL;
    lastEncR = encR;

    speedInput = (dL + dR) * 0.5;

    // Smoother Acceleration Logic:
    if (speedSetpoint < targetSpeed) {
      speedSetpoint += acceleration;
      if (speedSetpoint > targetSpeed) speedSetpoint = targetSpeed;
    } else if (speedSetpoint > targetSpeed) {
      speedSetpoint -= acceleration;
      if (speedSetpoint < targetSpeed) speedSetpoint = targetSpeed;
    }

    speedPID.Compute();  // outer loop: compute how much tilt to add for speed
    lastSpeedTime = now;
  }

  // combine speed output to change pitch setpoint (tilt target)
  pitchSetpoint = -0.729 + speedOutput;

  // inner loop: keep robot balanced
  pitchPID.Compute();

  // motor outputs: balance + turning offset
  double motorLeft = pitchOutput + turnPWM;
  double motorRight = pitchOutput - turnPWM;
  rotateMotor((int)motorLeft, (int)motorRight);
}