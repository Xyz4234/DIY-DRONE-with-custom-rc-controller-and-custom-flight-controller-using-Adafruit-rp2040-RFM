#include <SPI.h>
#include <RH_RF69.h>

#define RF69_FREQ 868.0

#if defined (__AVR_ATmega32U4__) 
  #define RFM69_CS    8
  #define RFM69_INT   7
  #define RFM69_RST   4
  #define LED        13
#elif defined(ADAFRUIT_FEATHER_M0) || defined(ADAFRUIT_FEATHER_M0_EXPRESS) || defined(ARDUINO_SAMD_FEATHER_M0)
  #define RFM69_CS    8
  #define RFM69_INT   3
  #define RFM69_RST   4
  #define LED        13
#elif defined(ARDUINO_ADAFRUIT_FEATHER_RP2040_RFM)
  #define RFM69_CS   16
  #define RFM69_INT  21
  #define RFM69_RST  17
  #define LED        LED_BUILTIN
#elif defined (__AVR_ATmega328P__)
  #define RFM69_CS    4
  #define RFM69_INT   3
  #define RFM69_RST   2
  #define LED        13
#elif defined(ESP8266)
  #define RFM69_CS    2
  #define RFM69_INT  15
  #define RFM69_RST  16
  #define LED         0
#elif defined(ARDUINO_ADAFRUIT_FEATHER_ESP32S2) || defined(ARDUINO_NRF52840_FEATHER) || defined(ARDUINO_NRF52840_FEATHER_SENSE)
  #define RFM69_CS   10
  #define RFM69_INT   9
  #define RFM69_RST  11
  #define LED        13
#elif defined(ESP32)
  #define RFM69_CS   33
  #define RFM69_INT  27
  #define RFM69_RST  13
  #define LED        13
#elif defined(ARDUINO_NRF52832_FEATHER)
  #define RFM69_CS   11
  #define RFM69_INT  31
  #define RFM69_RST   7
  #define LED        17
#endif

#define THR_PIN   A0
#define YAW_PIN   A1
#define ROLL_PIN  A2
#define PITCH_PIN A3
#define DEADBAND  30

RH_RF69 rf69(RFM69_CS, RFM69_INT);

int applyDeadband(int val) {
  if (abs(val - 512) < DEADBAND) return 512;
  return val;
}

void setup() {
  Serial.begin(115200);
  delay(3000);
  pinMode(LED, OUTPUT);
  pinMode(RFM69_RST, OUTPUT);
  digitalWrite(RFM69_RST, LOW);
  digitalWrite(RFM69_RST, HIGH); delay(10);
  digitalWrite(RFM69_RST, LOW);  delay(10);
  if (!rf69.init()) { Serial.println("RFM69 failed!"); while(1); }
  if (!rf69.setFrequency(RF69_FREQ)) { Serial.println("Freq failed!"); }
  rf69.setTxPower(20, true);
  Serial.println("TX ready!");
}

void loop() {
  int rawThr = analogRead(THR_PIN);
  int throttle = (rawThr <= 550) ? 0 : map(rawThr, 550, 1023, 0, 1023);
  int yaw   = applyDeadband(analogRead(YAW_PIN));
  int roll  = applyDeadband(analogRead(ROLL_PIN));
  int pitch = applyDeadband(analogRead(PITCH_PIN));

  uint8_t data[8];
  data[0] = throttle >> 8;  data[1] = throttle & 0xFF;
  data[2] = yaw      >> 8;  data[3] = yaw      & 0xFF;
  data[4] = roll     >> 8;  data[5] = roll      & 0xFF;
  data[6] = pitch    >> 8;  data[7] = pitch     & 0xFF;

  rf69.send(data, sizeof(data));
  rf69.waitPacketSent();

  digitalWrite(LED, HIGH); delay(10); digitalWrite(LED, LOW);

  Serial.print("THR:"); Serial.print(throttle);
  Serial.print(" YAW:"); Serial.print(yaw);
  Serial.print(" ROLL:"); Serial.print(roll);
  Serial.print(" PITCH:"); Serial.println(pitch);

  delay(20);
}