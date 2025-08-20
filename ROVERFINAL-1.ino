#include <Servo.h>

#include <Servo.h>
constexpr uint8_t motorR_pwm   = 12;
constexpr uint8_t motorR_dir1  = 34;
constexpr uint8_t motorR_dir2  = 35;
constexpr uint8_t encR_ch1     = 18;   // INT5

constexpr uint8_t motorL_pwm   = 8;
constexpr uint8_t motorL_dir1  = 37;
constexpr uint8_t motorL_dir2  = 36;
constexpr uint8_t encL_ch1     = 19;   // INT4

constexpr uint8_t motorA_pwm   = 9;
constexpr uint8_t motorA_dir1  = 43;
constexpr uint8_t motorA_dir2  = 42;
constexpr uint8_t encA_ch1     = 3;    // INT1

constexpr uint8_t motorG_pwm   = 5;
constexpr uint8_t motorG_dir1  = 58;
constexpr uint8_t motorG_dir2  = 59;

constexpr uint8_t servoPin     = 62;   // panning servo
constexpr uint8_t pingPin      = 66;   // HC-SR04 trig/echo
#define  BTSerial  Serial3                                        

/* ───────── ENCODER COUNTS ───────── */
volatile long enc_countR = 0, enc_countL = 0, enc_countA = 0;
bool autonomousMode      = false;

/* ───────── CONSTANTS ───────── */
constexpr uint8_t  BASE_SPEED      = 190;   // straight drive PWM
constexpr uint8_t  TURN_SPEED      = 150;   // PWM for point turns
constexpr uint16_t COUNTS_90_R     = 700;   // right-turn encoder counts
constexpr uint16_t COUNTS_90_L     = 620;   // left-turn  encoder counts
constexpr uint16_t TURN_TIMEOUT    = 4000;  // ms watchdog during turn
constexpr uint8_t  FRONT_TURN_DIST = 17;    // cm  – consider front blocked ≤ 20 cm
constexpr uint8_t  SIDE_CLEAR_DIST = 20;    // cm  – side open  > 25 cm
constexpr uint8_t  SIDE_TOO_CLOSE  = 20;    // cm  – wall < 10 cm
constexpr int8_t   STEER_GAIN      = 10;    // PWM delta when nudging
constexpr unsigned DECISION_PERIOD = 20;   // ms between nav cycles

Servo sensorServo;

/* ──────── FORWARD DECLARATIONS ──────── */
void moveForward(int spd);
void moveReverse(int spd);
void stopRover();
void turnLeft90();
void turnRight90();
void moveArm(int spd, bool d1, bool d2);
void stopArm();
void moveGripper(int spd, bool d1, bool d2);
void stopGripper();
void moveServo(int angle);
int  checkDistance(int angle);
void navigateMaze();
void handleCommand(char c, Stream &out);
void isr_encR();
void isr_encL();
void isr_encA();

/* ───────── SETUP ───────── */
void setup() {
  Serial.begin(115200);
  BTSerial.begin(115200);

  pinMode(motorR_pwm, OUTPUT); 
  pinMode(motorR_dir1, OUTPUT); 
  pinMode(motorR_dir2, OUTPUT);
  pinMode(motorL_pwm, OUTPUT);
  pinMode(motorL_dir1, OUTPUT); 
  pinMode(motorL_dir2, OUTPUT);
  pinMode(motorA_pwm, OUTPUT); 
  pinMode(motorA_dir1, OUTPUT);
  pinMode(motorA_dir2, OUTPUT);
  pinMode(motorG_pwm, OUTPUT); 
  pinMode(motorG_dir1, OUTPUT); 
  pinMode(motorG_dir2, OUTPUT);

  pinMode(encR_ch1, INPUT_PULLUP); 
  pinMode(encL_ch1, INPUT_PULLUP);
  pinMode(encA_ch1, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encR_ch1), isr_encR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encL_ch1), isr_encL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA_ch1), isr_encA, CHANGE);

  sensorServo.attach(servoPin);
  Serial.println(F("Rover ready – Phase 2"));
}

/* ───────── MAIN LOOP ───────── */
void loop() {
  if (BTSerial.available()) handleCommand(BTSerial.read(), BTSerial);
  if (Serial.available())   handleCommand(Serial.read(),   Serial);
  if (autonomousMode) navigateMaze();
}

/* ───────── COMMAND HANDLER ───────── */
void handleCommand(char c, Stream &out) {
  switch (c) {
    case 'f': moveForward(BASE_SPEED);  
    break;
    case 'b': moveReverse(BASE_SPEED);  
    break;
    case 's': stopRover();             
    break;
    case 'L': turnLeft90();             
    break;
    case 'R': turnRight90();            
    break;
    case 'u': moveArm(150, LOW , HIGH); 
    delay(800); 
    stopArm();     
    break;
    case 'd': moveArm(150, HIGH, LOW ); 
    delay(800); stopArm();     
    break;
    case 'o': moveGripper(120, HIGH, LOW); 
    delay(500); stopGripper(); 
    break;
    case 'c': moveGripper(120, LOW , HIGH); 
    delay(500); stopGripper(); 
    break;
    case 'l': moveServo(180);           
    break;
    case 'r': moveServo(  0);           
    break;
    case 'F': out.print(F("Front: ")); 
    out.println(checkDistance(90));  
    break;
    case 'X': out.print(F("Left : ")); 
    out.println(checkDistance(180)); 
    break;
    case 'Y': out.print(F("Right: ")); 
    out.println(checkDistance(0));   
    break;
    case 'e': out.print(F("L=")); 
              out.print(enc_countL);
              out.print(F(" R=")); 
              out.print(enc_countR);
              out.print(F(" A=")); 
              out.println(enc_countA); break;
    case 'a': autonomousMode = true;  
    out.println(F("AUTO ON"));  
    break;
    case 'q': autonomousMode = false; 
    stopRover(); 
    out.println(F("AUTO OFF")); 
    break;
    default : out.println(F("Unknown")); 
    break;
  }
}

/* ───────── NAVIGATION LOGIC ───────── */
void navigateMaze() {
  static unsigned long last = 0;
  if (millis() - last < DECISION_PERIOD) return;
  last = millis();

  int front = checkDistance(90);
  if (front > FRONT_TURN_DIST) {
    // front clear → drive straight with small steering
    int left  = checkDistance(180);
    int right = checkDistance(0);
    int spdL = BASE_SPEED, spdR = BASE_SPEED;
    if (left  < SIDE_TOO_CLOSE && right > SIDE_CLEAR_DIST) { 
      spdL += STEER_GAIN; spdR -= STEER_GAIN; 
      }
    else if (right < SIDE_TOO_CLOSE && left  > SIDE_CLEAR_DIST) { 
      spdL -= STEER_GAIN; spdR += STEER_GAIN; 
      }

    moveForward(0); // set dir only
    analogWrite(motorL_pwm, 
    constrain(spdL, 0, 255));
    analogWrite(motorR_pwm, 
    constrain(spdR, 0, 255));
    return;
  }

  // front blocked – stop then decide
  stopRover();
  int left  = checkDistance(180);
  int right = checkDistance(0);

  if (left > SIDE_CLEAR_DIST && left >= right) { 
    turnLeft90();  
    return; 
    }
  if (right > SIDE_CLEAR_DIST)                { 
    turnRight90(); 
    return;
    }
  turnRight90(); turnRight90();  // dead-end
}

/* ───────── MOTION HELPERS ───────── */
void moveForward(int spd) {
  digitalWrite(motorR_dir1, HIGH); 
  digitalWrite(motorR_dir2, LOW);
  digitalWrite(motorL_dir1, LOW ); 
  digitalWrite(motorL_dir2, HIGH);
  if (spd) { analogWrite(motorR_pwm, spd); 
  analogWrite(motorL_pwm, spd); }
}
void moveReverse(int spd) {
  digitalWrite(motorR_dir1, LOW); 
  digitalWrite(motorR_dir2, HIGH);
  digitalWrite(motorL_dir1, HIGH); 
  digitalWrite(motorL_dir2, LOW);
  analogWrite(motorR_pwm, spd); 
  analogWrite(motorL_pwm, spd);
}
void stopRover() { 
  analogWrite(motorR_pwm, 0); 
  analogWrite(motorL_pwm, 0); }

void turnLeft90() {
  enc_countL = enc_countR = 0;
  digitalWrite(motorR_dir1, HIGH); 
  digitalWrite(motorR_dir2, LOW);
  digitalWrite(motorL_dir1, HIGH); 
  digitalWrite(motorL_dir2, LOW);
  analogWrite(motorR_pwm, TURN_SPEED); 
  analogWrite(motorL_pwm, TURN_SPEED);
  unsigned long t0 = millis();
  while (((abs(enc_countL) + abs(enc_countR)) >> 1) < COUNTS_90_L &&
  millis() - t0 < TURN_TIMEOUT) {}
  stopRover();
}
void turnRight90() {
  enc_countL = enc_countR = 0;
  digitalWrite(motorR_dir1, LOW); 
  digitalWrite(motorR_dir2, HIGH);
  digitalWrite(motorL_dir1, LOW); 
  digitalWrite(motorL_dir2, HIGH);
  analogWrite(motorR_pwm, TURN_SPEED); 
  analogWrite(motorL_pwm, TURN_SPEED);
  unsigned long t0 = millis();
  while (((abs(enc_countL) + abs(enc_countR)) >> 1) < COUNTS_90_R &&
         millis() - t0 < TURN_TIMEOUT) {}
  stopRover();
}

/* ───────── ARM & GRIPPER ───────── */
void moveArm(int spd,bool d1,bool d2){
  digitalWrite(motorA_dir1,d1); 
  digitalWrite(motorA_dir2,d2);
  analogWrite(motorA_pwm,spd);
}
void stopArm() { 
  analogWrite(motorA_pwm,0); 
  }

void moveGripper(int spd,bool d1,bool d2){
  digitalWrite(motorG_dir1,d1); 
  digitalWrite(motorG_dir2,d2);
  analogWrite(motorG_pwm,spd);
}
void stopGripper() { 
analogWrite(motorG_pwm,0); 
}

/* ───────── SERVO & ULTRASONIC ───────── */
void moveServo(int angle){ 
  sensorServo.write(angle); 
  delay(300); }

int checkDistance(int angle){
  sensorServo.write(angle); 
  delay(250);               // settle
  pinMode(pingPin, OUTPUT);
  digitalWrite(pingPin, LOW);  
  delayMicroseconds(2);
  digitalWrite(pingPin, HIGH); 
  delayMicroseconds(5);
  digitalWrite(pingPin, LOW);
  pinMode(pingPin, INPUT);
  long dur = pulseIn(pingPin, HIGH, 15000);           // 15 ms ≈ 2.5 m
  return dur > 0 ? dur / 29 / 2 : 400;                // cm
}

/* ───────── INTERRUPT SERVICE ROUTINES ───────── */
void isr_encR(){ enc_countR++; }
void isr_encL(){ enc_countL++; }
void isr_encA(){ enc_countA++; }
