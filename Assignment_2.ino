
float desired_speed_left = 0;
float desired_speed_right  = 0;
float actual_speed_left  = 0;
float actual_speed_right   = 0;

float Kp = 1.0;  
const float Battery_Voltage = 7.8;

float error_r, error_l;
float Voltage_r, Voltage_l;
unsigned int PWM_r, PWM_l;

unsigned long desired_Ts_ms = 10;
unsigned long last_time_ms;
unsigned long start_time_ms;
float current_time;

//Arduino Pins for Motor direction and Velocity
const int enable_pin = 4;
const int right_sign = 7; // direction for right motor
const int left_sign  = 8; // direction for left motor
const int right_pwm  = 9; // PWM pin right motor
const int left_pwm   = 10; // PWM pin left motor

// Encoder pins for wheel direction and distance
const int left_A = 2;  // interrupt A channel right
const int right_A  = 3;  // interrupt A channel left
const int left_B = 5;  // B channel right
const int right_B  = 6;  // B channel left

// Encoder counts
volatile long right_encoderCount = 0;
volatile long left_encoderCount  = 0;

// Previous counts for velocity calculation
long prev_right_counts = 0;
long prev_left_counts  = 0;

#define COUNTS_PER_REV 3200
#define pi 3.14159265359

void setup() {
  Serial.begin(115200);

  // Motor driver pins 
  pinMode(enable_pin, OUTPUT);
  pinMode(right_sign, OUTPUT);
  pinMode(left_sign, OUTPUT);
  pinMode(right_pwm, OUTPUT);
  pinMode(left_pwm, OUTPUT);
  digitalWrite(enable_pin, HIGH);

  // Encoders
  pinMode(right_A, INPUT_PULLUP);
  pinMode(left_A, INPUT_PULLUP);
  pinMode(right_B, INPUT_PULLUP);
  pinMode(left_B, INPUT_PULLUP);

  // Attach interrupts for encoders
  attachInterrupt(digitalPinToInterrupt(right_A), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(left_A),  leftEncoderISR,  CHANGE);

  // Timing
  last_time_ms = millis();
  start_time_ms = last_time_ms;
}

void loop() {
  float Ts = (float)desired_Ts_ms / 1000.0; // sample time in seconds

// Code to input a new velocity in the Serial Monitor
if (Serial.available() > 0) {
    float newSpeed = Serial.parseFloat();   // read number from Serial
    if (newSpeed != 0) {                    // only update if a number was received
        desired_speed_left  = newSpeed;
        desired_speed_right = newSpeed;

        Serial.print("New desired speed set: ");
        Serial.println(newSpeed);
    }
}
  // Position (radians)
  long counts_r = right_encoderCount;
  long counts_l = left_encoderCount;

  float pos_r = 2 * pi * (float)counts_r / COUNTS_PER_REV;
  float pos_l = 2 * pi * (float)counts_l / COUNTS_PER_REV;

  // Velocity (rad/s)
  long delta_r = counts_r - prev_right_counts;
  long delta_l = counts_l - prev_left_counts;

  actual_speed_right = 2 * pi * (float)delta_r / (COUNTS_PER_REV * Ts);
  actual_speed_left  = 2 * pi * (float)delta_l / (COUNTS_PER_REV * Ts);

  prev_right_counts = counts_r;
  prev_left_counts  = counts_l;

  current_time = (float)(last_time_ms - start_time_ms) / 1000.0;

  // --- Proportional Control ---
  error_r   = desired_speed_right - actual_speed_right;
  Voltage_r = Kp * error_r;

  error_l   = desired_speed_left - actual_speed_left;
  Voltage_l = Kp * error_l;

  // Right motor direction & PWM
  if (Voltage_r > 0) {
    digitalWrite(right_sign, HIGH);
  } else {
    digitalWrite(right_sign, LOW);
  }
  PWM_r = (unsigned int)(255 * abs(Voltage_r) / Battery_Voltage);
  analogWrite(right_pwm, min(PWM_r, 255));

  // Left motor direction & PWM
  if (Voltage_l > 0) {
    digitalWrite(left_sign, HIGH);
  } else {
    digitalWrite(left_sign, LOW);
  }
  PWM_l = (unsigned int)(255 * abs(Voltage_l) / Battery_Voltage);
  analogWrite(left_pwm, min(PWM_l, 255));

  // Print data every 100 ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    Serial.print(current_time);
    Serial.print(pos_r);
    Serial.print(pos_l);
    Serial.print(actual_speed_right);
    Serial.println(actual_speed_left);
    lastPrint = millis();
  }

  // Wait until sample time
if (millis() - last_time_ms < desired_Ts_ms) return;
last_time_ms = millis();

}

// ===== Encoder ISRs =====
void rightEncoderISR() {
  int A = digitalRead(right_A);
  int B = digitalRead(right_B);
  if (A == B) right_encoderCount++;
  else        right_encoderCount--;
}

void leftEncoderISR() {
  int A = digitalRead(left_A);
  int B = digitalRead(left_B);
  if (A == B) left_encoderCount++;
  else        left_encoderCount--;
}



