#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

int enA = 3;  
int in1 = 1;
int in2 = 2;

int enB = 11; 
int in3 = 12;
int in4 = 13;

const int TRIG_PIN = A3;  
const int ECHO_PIN = 0; 

const int LEFT_SPEED  = 200;
const int RIGHT_SPEED = 220;

const int TURN_LEFT_SPEED  = 200; 
const int TURN_RIGHT_SPEED = 200; 
const unsigned long TURN_TIME_MS = 1000;

const float STOP_DISTANCE_CM = 50.0;

float readDistanceCM();
void moveForward();
void stopMotors();
void turnRight90();

void setup() {
  lcd.begin(16, 2);
  lcd.print("Ultrasonic+Turn");
  delay(1000);
  lcd.clear();

  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  stopMotors();
}

void loop() {
  float dist = readDistanceCM();

  lcd.setCursor(0, 0);
  lcd.print("Dist:");
  if (dist < 0) {
    lcd.print("---   ");  
  } else {
    lcd.print(dist, 1);
    lcd.print("cm   ");
  }

  if (dist > 0 && dist <= STOP_DISTANCE_CM) {
    lcd.setCursor(0, 1);
    lcd.print("Status: TURN   ");
    turnRight90();
    moveForward();
  } else {
    moveForward();
    lcd.setCursor(0, 1);
    lcd.print("Status: GO     ");
  }

  delay(100);
}


float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0) {
    return -1; 
  }


  float distance = duration * 0.0343 / 2.0; 
  return distance;
}


void moveForward() {
 
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  analogWrite(enA, LEFT_SPEED);

  
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
  analogWrite(enB, RIGHT_SPEED);
}


void stopMotors() {
  analogWrite(enA, 0);
  analogWrite(enB, 0);

  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}


void turnRight90() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  analogWrite(enA, TURN_LEFT_SPEED);

  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
  analogWrite(enB, TURN_RIGHT_SPEED);

  unsigned long start = millis();
  while (millis() - start < TURN_TIME_MS) {

  stopMotors();
  delay(100);
}