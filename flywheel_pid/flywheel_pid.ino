#include <math.h>

// Analog input pins for potentiometers
constexpr int KP_PIN = A0;
constexpr int KI_PIN = A1;
constexpr int KD_PIN = A2;
constexpr int KFEEDFORWARD_PIN = A3;
constexpr int SETPOINT_PIN = A4;

constexpr int PWM_PIN = 9;
constexpr int PWML_PIN = 8;
constexpr int ENCODER_PIN = 2;
constexpr int ENABLE_PIN = 3;

// control loop timing
const unsigned long CONTROL_PERIOD = 10; // ms
unsigned long controlTime = 0;

// serial tx timing
const unsigned long TX_PERIOD = 100; // ms
unsigned long txTime = 0;

// PID
double kP = 0.0;
double kI = 0.0;
double kD = 0.0;
double kFeedForward = 0.0;
double setpoint = 0.0;
double integral = 0.0;
double previousError = 0.0;
double output = 0.0;
double motor_output = 0.0;

constexpr double MAX_KP = 6.00;
constexpr double MAX_KI = 6.00;
constexpr double MAX_KD = 0.2;
constexpr double MAX_KFF = 1.;
constexpr double IZONE = 1000;

constexpr uint8_t MAX_OUTPUT = 255;

// encoder
constexpr double PULSE_PER_REVOLUTION = 8192.0 / 4.0;
constexpr double MAX_RPM = 1600.0;
constexpr double ALPHA = 0.1; // smaller = smoother

volatile unsigned long pulseCount = 0;
double rawVelocity = 0;
double filteredVelocity = 0;

double pulsesToRPM(unsigned long pulses)
{
  // RPM = (pulses per interval) * (60000 / interval_ms) / pulses_per_revolution
  return ((double)pulses) / (PULSE_PER_REVOLUTION * (double)CONTROL_PERIOD / 60000.0f);
}

double roundTo50(double x)
{
  return round(x / 50.0) * 50.0;
}

void encoderInterrupt()
{
  ++pulseCount;
}

void setup()
{
  Serial.begin(115200);

  // Configure pins
  pinMode(PWM_PIN, OUTPUT);
  pinMode(PWML_PIN, OUTPUT);
  pinMode(KP_PIN, INPUT);
  pinMode(KI_PIN, INPUT);
  pinMode(KD_PIN, INPUT);
  pinMode(KFEEDFORWARD_PIN, INPUT);
  pinMode(SETPOINT_PIN, INPUT);
  pinMode(ENCODER_PIN, INPUT);
  pinMode(ENABLE_PIN, INPUT_PULLUP);

  digitalWrite(PWML_PIN, LOW);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderInterrupt, RISING);

  unsigned long now = millis();
  controlTime = now;
  txTime = now;

  Serial.println("Flywheel PID Controller Started");
}

void loop()
{
  const unsigned long currentTime = millis();
  const double dt = (double)(currentTime - controlTime) / 1000.0;

  if (currentTime - controlTime >= CONTROL_PERIOD)
  {
    noInterrupts();
    const unsigned long pulsesThisInterval = pulseCount;
    pulseCount = 0;
    interrupts();

    // Read potentiometer values (0-1023) and scale to reasonable PID gains
    // Scale to 0.0-10.0 range for gains
    double seconds = (double)CONTROL_PERIOD / 1000.0;
    kP = (double)map(analogRead(KP_PIN), 0, 1023, 0, 1000) / (1000.0 / MAX_KP);
    kI = (double)map(analogRead(KI_PIN), 0, 1023, 0, 1000) / (1000.0 / MAX_KI);
    kD = (double)map(analogRead(KD_PIN), 0, 1023, 0, 1000) / (1000.0 / MAX_KD);
    kFeedForward = map(analogRead(KFEEDFORWARD_PIN), 0, 1023, 0, 1000) / (1000.0 / MAX_KFF);
    const bool enabled = digitalRead(ENABLE_PIN) && (kP > 0.0 || kI > 0.0 || kD > 0.0 || kFeedForward > 0.0);

    // Read setpoint (scale 0-1023 to 0-255 PWM range as target)
    setpoint = map(analogRead(SETPOINT_PIN), 0, 1023, 0, MAX_RPM);
    setpoint = roundTo50(setpoint);

    controlTime = currentTime;
    rawVelocity = pulsesToRPM(pulsesThisInterval);
    filteredVelocity = ALPHA * rawVelocity + (1 - ALPHA) * filteredVelocity;

    // if (pulsesThisInterval > 0)
    // {
    //   Serial.print("**** ");
    //   Serial.println(pulsesThisInterval);
    // }
    const double error = setpoint - filteredVelocity;

    // PID calculations
    // Proportional term
    double pTerm = kP * error;

    // Integral term

    double iTerm = 0.0;
    if (fabs(error) < IZONE)
    {
      integral += error * dt;
      integral = constrain(integral, -MAX_OUTPUT / kI, MAX_OUTPUT / kI);
      iTerm = kI * integral;
    }
    else
    {
      integral = 0.0;
    }

    // Derivative term
    double dTerm = 0.f;
    if (dt > 0.0)
    {
      dTerm = kD * (error - previousError) / dt;
      previousError = error;
    }

    // Feedforward term
    double ffTerm = kFeedForward * setpoint;

    // Calculate total output
    output = pTerm + iTerm + dTerm;

    // Constrain output to valid PWM range (0-255)
    motor_output = (int)constrain(output + ffTerm, 0, MAX_OUTPUT);

    // safety
    if (!enabled || setpoint <= 100.0)
    {
      output = 0.f;
      motor_output = 0;
      integral = 0.f;
    }

    // Write PWM signal to motor controller
    analogWrite(PWM_PIN, motor_output);

    // transmit serial data
    if (currentTime - txTime >= TX_PERIOD)
    {
      txTime = currentTime;
      Serial.print("SP:");
      Serial.print(setpoint);
      Serial.print(" VEL:");
      Serial.print(filteredVelocity);
      Serial.print(" kP:");
      Serial.print(kP, 4);
      Serial.print(" kI:");
      Serial.print(kI, 4);
      Serial.print(" kD:");
      Serial.print(kD, 4);
      Serial.print(" kFF:");
      Serial.print(kFeedForward, 4);
      Serial.print(" OUT:");
      Serial.println(enabled ? motor_output : -1.0);
    }
  }

  // delay(5); // 10ms loop delay
}
