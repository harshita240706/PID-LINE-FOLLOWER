
const int IR_PIN[5] = {A0, A1, A2, A3, A4};
int IR_VAL[5];


#define LINE_DETECTED LOW


#define ENA 5   
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENB 10 


int baseSpeed   = 150;   
int maxSpeed    = 255;
int minSpeed    = 0;


float Kp = 25.0;
float Ki = 0.0;
float Kd = 15.0;


int error = 0;
int lastError = 0;
float integral = 0;
float derivative = 0;
float PIDvalue = 0;

int weights[5] = {-2, -1, 0, 1, 2};

void setup() {
  for (int i = 0; i < 5; i++) pinMode(IR_PIN[i], INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  Serial.begin(9600);
}

void loop() {
  readSensors();
  calculateError();
  computePID();
  driveMotors();

}


void readSensors() {
  for (int i = 0; i < 5; i++) {
    IR_VAL[i] = digitalRead(IR_PIN[i]);
  }
}


void calculateError() {
  int activeCount = 0;
  int weightedSum = 0;

  for (int i = 0; i < 5; i++) {
    if (IR_VAL[i] == LINE_DETECTED) {
      weightedSum += weights[i];
      activeCount++;
    }
  }

  if (activeCount > 0) {
    error = (weightedSum * 100) / activeCount;
    lastError = error; 
  } else {

    error = (lastError > 0) ? 300 : (lastError < 0 ? -300 : 0);
  }
}


void computePID() {
  integral += error;
 
  integral = constrain(integral, -3000, 3000);

  derivative = error - lastError;

  PIDvalue = (Kp * error) + (Ki * integral) + (Kd * derivative);
}


void driveMotors() {
  int leftSpeed  = baseSpeed - PIDvalue;
  int rightSpeed = baseSpeed + PIDvalue;

  leftSpeed  = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  // Both motors forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}