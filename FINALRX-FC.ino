#include <SPI.h>
#include <RH_RF69.h>
#include <Wire.h>
#include <Servo.h>

#define RF69_FREQ 868.0

#if defined (__AVR_ATmega32U4__) 
  #define RFM69_CS     8
  #define RFM69_INT    7
  #define RFM69_RST    4
  #define LED         13
#elif defined(ADAFRUIT_FEATHER_M0) || defined(ADAFRUIT_FEATHER_M0_EXPRESS) || defined(ARDUINO_SAMD_FEATHER_M0)
  #define RFM69_CS     8
  #define RFM69_INT    3
  #define RFM69_RST    4
  #define LED         13
#elif defined(ARDUINO_ADAFRUIT_FEATHER_RP2040_RFM)
  #define RFM69_CS    16
  #define RFM69_INT   21
  #define RFM69_RST   17
  #define LED         LED_BUILTIN
#elif defined (__AVR_ATmega328P__)
  #define RFM69_CS     4
  #define RFM69_INT    3
  #define RFM69_RST    2
  #define LED         13
#elif defined(ESP8266)
  #define RFM69_CS     2
  #define RFM69_INT   15
  #define RFM69_RST   16
  #define LED          0
#elif defined(ARDUINO_ADAFRUIT_FEATHER_ESP32S2) || defined(ARDUINO_NRF52840_FEATHER) || defined(ARDUINO_NRF52840_FEATHER_SENSE)
  #define RFM69_CS    10
  #define RFM69_INT    9
  #define RFM69_RST   11
  #define LED         13
#elif defined(ESP32)
  #define RFM69_CS    33
  #define RFM69_INT   27
  #define RFM69_RST   13
  #define LED         13
#elif defined(ARDUINO_NRF52832_FEATHER)
  #define RFM69_CS    11
  #define RFM69_INT   31
  #define RFM69_RST    7
  #define LED         17
#endif

#define ESC1_PIN 24
#define ESC2_PIN 25
#define ESC3_PIN 11
#define ESC4_PIN 12

#define FAILSAFE_MS 500
#define ARM_HOLD_MS 2000
#define MIN_THR 1150
#define MAX_THR 1850
#define LOOP_US 4000

#define MPU_ADDR 0x68
#define ALPHA 0.98

RH_RF69 rf69(RFM69_CS, RFM69_INT);
Servo esc1, esc2, esc3, esc4;

int rc_throttle = 0, rc_yaw = 512, rc_pitch = 512, rc_roll = 512;
bool armed = false;
unsigned long armTimer = 0, lastPacketMs = 0, loopTimer = 0;
float yaw_target = 0;

float roll_angle = 0, pitch_angle = 0, yaw_angle = 0;

float gx_off = 0, gy_off = 0, gz_off = 0;
float ax_off = 0, ay_off = 0, az_off = 0;

float roll_Kp  = 2.5, roll_Ki  = 0.01, roll_Kd  = 0.1;
float pitch_Kp = 2.5, pitch_Ki = 0.01, pitch_Kd = 0.1;
float yaw_Kp   = 2.0, yaw_Ki   = 0.0,  yaw_Kd   = 0.0;

struct PIDState { float integral; float prevError; };
PIDState pidRoll = {0,0}, pidPitch = {0,0}, pidYaw = {0,0};

void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

void readMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t raw_ax = Wire.read()<<8 | Wire.read();
  int16_t raw_ay = Wire.read()<<8 | Wire.read();
  int16_t raw_az = Wire.read()<<8 | Wire.read();
  Wire.read(); Wire.read(); // temp
  int16_t raw_gx = Wire.read()<<8 | Wire.read();
  int16_t raw_gy = Wire.read()<<8 | Wire.read();
  int16_t raw_gz = Wire.read()<<8 | Wire.read();

  ax = raw_ax / 16384.0;
  ay = raw_ay / 16384.0;
  az = raw_az / 16384.0;
  gx = raw_gx / 131.0;
  gy = raw_gy / 131.0;
  gz = raw_gz / 131.0;
}

void calibrateMPU() {
  Serial.println("Kalibrerar MPU...");
  float sax=0,say=0,saz=0,sgx=0,sgy=0,sgz=0;
  for (int i = 0; i < 500; i++) {
    float ax,ay,az,gx,gy,gz;
    readMPU(ax,ay,az,gx,gy,gz);
    sax+=ax; say+=ay; saz+=az;
    sgx+=gx; sgy+=gy; sgz+=gz;
    delay(3);
  }
  ax_off = sax/500.0;
  ay_off = say/500.0;
  az_off = saz/500.0 - 1.0;
  gx_off = sgx/500.0;
  gy_off = sgy/500.0;
  gz_off = sgz/500.0;
  Serial.println("Kalibrering klar!");
}

void updateIMU(float dt) {
  float ax,ay,az,gx,gy,gz;
  readMPU(ax,ay,az,gx,gy,gz);

  ax -= ax_off; ay -= ay_off; az -= az_off;
  gx -= gx_off; gy -= gy_off; gz -= gz_off;

  // MPU roterad: X pekar uppåt, Y pekar vänster
  // Remappa så att roll = höger/vänster, pitch = fram/bak
  float real_roll_rate  = -gy;   // Y-gyro inverterad = roll
  float real_pitch_rate =  gx;   // X-gyro = pitch
  float real_yaw_rate   = -gz;   // Z-gyro inverterad

  // Accelerometer vinklar — remappade
  float acc_roll  = atan2(-ay, az) * 180.0 / PI;
  float acc_pitch = atan2( ax, az) * 180.0 / PI;

  // Komplementärt filter
  roll_angle  = ALPHA * (roll_angle  + real_roll_rate  * dt) + (1.0 - ALPHA) * acc_roll;
  pitch_angle = ALPHA * (pitch_angle + real_pitch_rate * dt) + (1.0 - ALPHA) * acc_pitch;
  yaw_angle  += real_yaw_rate * dt;
}

float computePID(float sp, float actual, float dt, float Kp, float Ki, float Kd, PIDState &s) {
  float error = sp - actual;
  float P = Kp * error;
  s.integral = constrain(s.integral + error * dt, -150, 150);
  float I = Ki * s.integral;
  float D = Kd * (error - s.prevError) / dt;
  s.prevError = error;
  return P + I + D;
}

void stopMotors() {
  esc1.writeMicroseconds(1000); esc2.writeMicroseconds(1000);
  esc3.writeMicroseconds(1000); esc4.writeMicroseconds(1000);
}

void checkRadio() {
  if (!rf69.available()) return;
  uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  uint8_t len = sizeof(buf);
  if (!rf69.recv(buf, &len)) return;
  if (len < 8) return;

  rc_throttle = (buf[0] << 8) | buf[1];
  rc_yaw      = (buf[2] << 8) | buf[3];
  rc_roll     = (buf[4] << 8) | buf[5];
  rc_pitch    = (buf[6] << 8) | buf[7];
  lastPacketMs = millis();

  digitalWrite(LED, HIGH); delay(5); digitalWrite(LED, LOW);
}

void checkArming() {
  bool armGesture = (rc_throttle < 50);

  if (!armed && armGesture) {
    if (armTimer == 0) armTimer = millis();
    if (millis() - armTimer > ARM_HOLD_MS) {
      armed = true;
      armTimer = 0;
      yaw_target = yaw_angle;
      Serial.println(">>> ARMED <<<");
    }
  } else if (armed && rc_throttle < 50) {
    armed = false;
    armTimer = 0;
    Serial.println(">>> DISARMED <<<");
  } else {
    armTimer = 0;
  }
}

void setup() {
  Serial.begin(115200);
  delay(3000);

  esc1.attach(ESC1_PIN, 1000, 2000); esc2.attach(ESC2_PIN, 1000, 2000);
  esc3.attach(ESC3_PIN, 1000, 2000); esc4.attach(ESC4_PIN, 1000, 2000);
  stopMotors();

  pinMode(LED, OUTPUT);
  pinMode(RFM69_RST, OUTPUT);
  digitalWrite(RFM69_RST, HIGH); delay(10);
  digitalWrite(RFM69_RST, LOW);  delay(10);

  if (!rf69.init()) { Serial.println("RFM69 failed!"); while(1); }
  rf69.setFrequency(RF69_FREQ);
  rf69.setTxPower(20, true);

  Wire.begin();
  writeMPU(0x6B, 0x00); // wake up MPU
  writeMPU(0x1B, 0x00); // gyro ±250°/s
  writeMPU(0x1C, 0x00); // accel ±2g
  writeMPU(0x1A, 0x03); // DLPF 44Hz

  calibrateMPU();

  float ax,ay,az,gx,gy,gz;
  readMPU(ax,ay,az,gx,gy,gz);
  roll_angle  = atan2(-ay, az) * 180.0 / PI;
  pitch_angle = atan2( ax, az) * 180.0 / PI;

  Serial.println("RX ready!");
  loopTimer = micros();
}

void loop() {
  while (micros() - loopTimer < LOOP_US);
  float dt = (micros() - loopTimer) / 1000000.0;
  loopTimer = micros();

  checkRadio();
  updateIMU(dt);

  if (millis() - lastPacketMs > FAILSAFE_MS) {
    if (armed) { armed = false; Serial.println("Failsafe!"); }
    stopMotors();
    return;
  }

  checkArming();
  if (!armed) { stopMotors(); return; }

  int thr = map(rc_throttle, 0, 1023, 1000, MAX_THR);
  float roll_sp  = map(rc_roll,  0, 1023, -30, 30);
  float pitch_sp = map(rc_pitch, 0, 1023, -30, 30);

  float yaw_rate = map(rc_yaw, 0, 1023, -120, 120);
  if (abs(rc_yaw - 512) > 50) yaw_target += yaw_rate * dt;

  float r_out = computePID(roll_sp,   roll_angle,  dt, roll_Kp,  roll_Ki,  roll_Kd,  pidRoll);
  float p_out = computePID(pitch_sp,  pitch_angle, dt, pitch_Kp, pitch_Ki, pitch_Kd, pidPitch);
  float y_out = computePID(yaw_target, yaw_angle,  dt, yaw_Kp,   yaw_Ki,   yaw_Kd,   pidYaw);

  if (thr < MIN_THR) { stopMotors(); return; }

  int m1 = constrain(thr + p_out - r_out - y_out, 1000, 2000);
  int m2 = constrain(thr + p_out + r_out + y_out, 1000, 2000);
  int m3 = constrain(thr - p_out - r_out + y_out, 1000, 2000);
  int m4 = constrain(thr - p_out + r_out - y_out, 1000, 2000);

  esc1.writeMicroseconds(m1); esc2.writeMicroseconds(m2);
  esc3.writeMicroseconds(m3); esc4.writeMicroseconds(m4);
}