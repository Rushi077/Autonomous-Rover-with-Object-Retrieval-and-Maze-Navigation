#include <Servo.h>

// Left wheel motor
int motorL = 8;
int motorL_dir1 = 37;
int motorL_dir2 = 36;
int encL_ch1 = 19;
int encL_ch2 = 38;

// Right wheel motor
int motorR = 12;
int motorR_dir1 = 34;
int motorR_dir2 = 35;
int encR_ch1 = 18;
int encR_ch2 = 31;

// Arm motor
int motorA = 9;
int motorA_dir1 = 43;
int motorA_dir2 = 42;
int encA_ch1 = 3;
int encA_ch2 = 49;


// Gripper motor
int motorG = 5;
int motorG_dir1 = 58;
int motorG_dir2 = 59;
int servoPin = 62;
int pingPin = 66;
//int tiltPin = 63;

//declered servo
Servo sensorServo;

void setup() {
  Serial.begin(115200);

  pinMode(motorL, OUTPUT);
  pinMode(motorL_dir1, OUTPUT);
  pinMode(motorL_dir2, OUTPUT);

  pinMode(motorR, OUTPUT);
  pinMode(motorR_dir1, OUTPUT);
  pinMode(motorR_dir2, OUTPUT);

  pinMode(motorA, OUTPUT);
  pinMode(motorA_dir1, OUTPUT);
  pinMode(motorA_dir2, OUTPUT);

  pinMode(motorG, OUTPUT);
  pinMode(motorG_dir1, OUTPUT);
  pinMode(motorG_dir2, OUTPUT);

  sensorServo.attach(servoPin);

  Serial.println("Ready to Move! Enter 'f', 's', 'u' (arm up), 'd' (arm down), 'l' (look left), 'r' (look right), 'o' (gripper open), 'c' (gripper close)");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();

    switch (command) {
      case 'f':
        moveForward(200);
        Serial.println("Moving Forward");
        break;

      case 's':
        stopRover();
        Serial.println("Stopped");
        break;

      case 'd':
        moveArm(150, HIGH, LOW);
        delay(1000);
        stopArm();
        Serial.println("Arm Down");
        break;

      case 'u':
        moveArm(150, LOW, HIGH);
        delay(1000);
        stopArm();
        Serial.println("Arm Up");
        break;

      case 'o':
        moveGripper(450, HIGH, LOW);
        delay(1000);
        stopGripper();
        Serial.println("Gripper Opened");
        break;

      case 'c':
        moveGripper(450, LOW, HIGH);
        delay(1000);
        stopGripper();
        Serial.println("Gripper Closed");
        break;

      case 'r':
        moveServo(0);
        delay(500); // Extra short delay after command
        Serial.println("Servo Left");
        break;

      case 'l':
        moveServo(180);
        delay(500); // Extra short delay after command
        Serial.println("Servo Right");
        break;

      case 'F':
        Serial.print("Front distance: ");
        Serial.print(checkDistance(90));
        Serial.println(" cm");
        break;

      case 'X':
        Serial.print("Left distance: ");
        Serial.print(checkDistance(180));
        Serial.println(" cm");
        break;

      case 'Y':
        Serial.print("Right distance: ");
        Serial.print(checkDistance(0));
        Serial.println(" cm");
        break;

      default:
        Serial.println("Unknown Command");
        break;
    }
  }
}

void moveForward(int speed) {
  digitalWrite(motorR_dir1, HIGH);
  digitalWrite(motorR_dir2, LOW);
  digitalWrite(motorL_dir1, HIGH);
  digitalWrite(motorL_dir2, LOW);

  analogWrite(motorR, speed);
  analogWrite(motorL, speed);
}

void stopRover() {
  analogWrite(motorR, 0);
  analogWrite(motorL, 0);
}

void moveArm(int speed, bool dir1, bool dir2) {
  digitalWrite(motorA_dir1, dir1);
  digitalWrite(motorA_dir2, dir2);
  analogWrite(motorA, speed);
}

void stopArm() {
  analogWrite(motorA, 0);
}
void moveServo(int angle) {
  sensorServo.write(angle);
  delay(1000);
}
void moveGripper(int speed, bool dir1, bool dir2) {
  digitalWrite(motorG_dir1, dir1);
  digitalWrite(motorG_dir2, dir2);
  analogWrite(motorG, speed);
}

void stopGripper() {
  analogWrite(motorG, 0);
}
int checkDistance(int angle) {
  sensorServo.write(angle);
  delay(500); // allow servo to reach position

  long duration;
  pinMode(pingPin, OUTPUT);
  digitalWrite(pingPin, LOW);
  delayMicroseconds(2);
  digitalWrite(pingPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(pingPin, LOW);

  pinMode(pingPin, INPUT);
  duration = pulseIn(pingPin, HIGH);

  int distance = duration / 29 / 2; // Convert to cm
  return distance;
}