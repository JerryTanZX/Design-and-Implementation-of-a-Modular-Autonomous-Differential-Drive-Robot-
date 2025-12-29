#include <LiquidCrystal.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

LiquidCrystal lcd(8,9,4,5,6,7);
Adafruit_MPU6050 mpu;

int enA = 3;        
int in1 = 1; 
int in2 = 2;

int enB = 11;         
int in3 = 12;
int in4 = 13;

float pitch = 0;
float pitchOffset = 0;
float gyroY_offset = 0;
float gyroZ_offset = 0;
unsigned long lastTime = 0;
float maxRecordedPitch = 0;

const int STATE_FORWARD = 0;  
const int STATE_CLIMBING = 1;  
const int STATE_TOP = 2;      
const int STATE_SPINNING = 3; 
const int STATE_DESCENDING = 4; 
int robotState = STATE_FORWARD;

void setup() {

  lcd.begin(16, 2);
  lcd.print("Init MPU...");
  
  pinMode(enA, OUTPUT); pinMode(enB, OUTPUT);
  pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);

  if (!mpu.begin()) {
    lcd.setCursor(0, 1);
    lcd.print("MPU Fail!");
    while (1);
  }
  
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  lcd.clear();
  lcd.print("Calibrating...");
  lcd.setCursor(0,1);
  lcd.print("Keep Flat!");
  
  float pitchSum = 0;
  float ySum = 0, zSum = 0;

  for(int i=0; i<500; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float p = atan2(a.acceleration.x, sqrt(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z)) * RAD_TO_DEG;
    
    pitchSum += p;
    ySum += g.gyro.y;
    zSum += g.gyro.z;
    delay(2);
  }
  
  pitchOffset = pitchSum / 500.0; 
  gyroY_offset = ySum / 500.0;
  gyroZ_offset = zSum / 500.0;

  lcd.clear();
  lcd.print("Go!");
  delay(1000);
  lcd.clear();

  lastTime = millis();
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  lastTime = currentTime;

  float accelPitch = atan2(a.acceleration.x, sqrt(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z)) * RAD_TO_DEG;
  accelPitch -= pitchOffset; 

  float gyroRateY = -1.0 * ((g.gyro.y - gyroY_offset) * RAD_TO_DEG);

  pitch = 0.98 * (pitch + gyroRateY * dt) + 0.02 * accelPitch;

  static unsigned long lastLCD = 0;
  if (millis() - lastLCD > 200) {
    lcd.setCursor(0, 0);
    if(robotState == STATE_FORWARD) lcd.print("Mode: Forward   ");
    if(robotState == STATE_CLIMBING) lcd.print("Mode: Climbing  ");
    if(robotState == STATE_TOP)      lcd.print("Mode: Top Reach ");
    if(robotState == STATE_DESCENDING) lcd.print("Mode: Descend   ");

    lcd.setCursor(0, 1);
    lcd.print("Angle: "); 
    lcd.print(pitch, 1); 
    lcd.print((char)223); 
    lcd.print("      "); 
    
    lastLCD = millis();
  }

  
  switch (robotState) {
    case STATE_FORWARD:
      runForward(180, 180);
      if (pitch > 15) {
        robotState = STATE_CLIMBING;
        maxRecordedPitch = 0; 
      }
      break;

    case STATE_CLIMBING:
      runForward(180, 180);

      if (pitch > maxRecordedPitch) {
        maxRecordedPitch = pitch;
      }

      if (pitch < 15) {
        robotState = STATE_TOP;
      }
      break;

    case STATE_TOP:
      stopMotors();
      delay(4000); 
      
      robotState = STATE_SPINNING;
      perform360Spin();
      
      robotState = STATE_DESCENDING;
      lastTime = millis(); 
      break;

    case STATE_SPINNING:
      break;

    case STATE_DESCENDING:
      runForward(120,120);
      break;
  }
}

void runForward(int speedLeft, int speedRight) {
  analogWrite(enA, speedLeft);
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);

  analogWrite(enB, speedRight);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void stopMotors() {
  lcd.clear();
  analogWrite(enA, 0);
  analogWrite(enB, 0);
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  lcd.setCursor(0, 0);
  lcd.print("Ramp Angle:"); lcd.print((int)maxRecordedPitch); lcd.print((char)223);
}

void perform360Spin() {
  lcd.clear();
  lcd.print("Spinning...");
  
  float currentYaw = 0;
  float spinPitch = pitch; 
  unsigned long spinLastTime = millis();

  analogWrite(enA, 215); 
  digitalWrite(in1, HIGH); 
  digitalWrite(in2, LOW);
  
  analogWrite(enB, 215); 
  digitalWrite(in3, LOW);  
  digitalWrite(in4, HIGH);
  
  while (abs(currentYaw) < 360) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    unsigned long t = millis();
    float dt = (t - spinLastTime) / 1000.0;
    spinLastTime = t;
    
    float gyroZ = (g.gyro.z - gyroZ_offset) * RAD_TO_DEG;
    currentYaw += gyroZ * dt;

    if (millis() % 150 == 0) {
        lcd.setCursor(0, 1);
        lcd.print("Max:"); lcd.print((int)maxRecordedPitch); 
        lcd.print(" Y:"); lcd.print((int)abs(currentYaw));
        lcd.print("  ");
    }
  }
  
  stopMotors();
  delay(500); 
}