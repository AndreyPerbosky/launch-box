/* LAUNCH BOX firmware. Arduino Nano (ATmega328P, 5 V). No extra libraries.
   Sends the controls to the PC app 100 times a second and shows the text it sends back on the LCD.

   A0 joystick VRX             D2 PTT            LCD without a backpack (16 pins):
   A1 joystick VRY             D3 VIEW             D7 RS, D8 E, D9 D4, D10 D5, D11 D6, D12 D7
   A2 rudder pot               D4 GEAR             RW and VSS to GND, VDD to 5V, V0 to GND through 1k-2k
   A3 airbrake pot             D5 REL (release)    A to 5V through 220R, K to GND
   A6 trim pot                 D6 stick click    LCD with a 4-pin I2C backpack: A4 SDA, A5 SCL (found by itself)
   Buttons go between the pin and GND.

   To PC:   S,x,y,rudder,brake,trim,buttons*CS     axes 0..4092, buttons as bits, CS = XOR of the text before '*' (hex)
   From PC: 1<text> or 2<text> for LCD line 1 / 2, H for hello                                              */
#include <Wire.h>

const uint8_t AXIS[5] = {A0, A1, A2, A3, A6};
const uint8_t BTN[5] = {2, 3, 4, 5, 6};
const uint8_t RS = 7, EN = 8, DB[4] = {9, 10, 11, 12};

uint8_t i2cAddr = 0;                       // 0 = LCD wired straight to the pins
uint8_t btnState = 0, btnCount[5];
char rx[20];
uint8_t rxLen = 0;
unsigned long lastSend = 0, lastPc = 0;
bool waiting = false;

void nibble(uint8_t n, bool rs) {
  if (i2cAddr) {                           // PCF8574: P0 RS, P1 RW, P2 E, P3 backlight, P4-7 data
    uint8_t b = (n << 4) | 0x08 | (rs ? 1 : 0);
    Wire.beginTransmission(i2cAddr);
    Wire.write(b | 0x04);
    Wire.write(b);
    Wire.endTransmission();
  } else {
    digitalWrite(RS, rs);
    for (uint8_t i = 0; i < 4; i++) digitalWrite(DB[i], (n >> i) & 1);
    digitalWrite(EN, HIGH); delayMicroseconds(1);
    digitalWrite(EN, LOW);
  }
  delayMicroseconds(45);
}
void lcdByte(uint8_t b, bool rs) { nibble(b >> 4, rs); nibble(b & 15, rs); }

void lcdLine(uint8_t row, const char *s) {
  lcdByte(row ? 0xC0 : 0x80, false);
  for (uint8_t i = 0; i < 16; i++) lcdByte(*s ? *s++ : ' ', true);
}

void lcdBegin() {
  digitalWrite(A4, HIGH); digitalWrite(A5, HIGH);   // pull-ups on, so an empty bus reads as "nobody there"
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  for (uint8_t a = 0x20; a <= 0x3F && !i2cAddr; a++) {
    if (a == 0x28) a = 0x38;
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) i2cAddr = a;
  }
  if (!i2cAddr) {
    pinMode(RS, OUTPUT); pinMode(EN, OUTPUT);
    for (uint8_t i = 0; i < 4; i++) pinMode(DB[i], OUTPUT);
  }
  delay(50);
  for (uint8_t i = 0; i < 3; i++) { nibble(3, false); delay(5); }
  nibble(2, false);
  lcdByte(0x28, false); lcdByte(0x0C, false); lcdByte(0x06, false);
  lcdByte(0x01, false); delay(2);
}

uint16_t readAxis(uint8_t pin) {           // 8 readings averaged, scaled to 0..4092
  uint16_t sum = 0;
  analogRead(pin);                         // first reading after switching pins is thrown away
  for (uint8_t i = 0; i < 8; i++) sum += analogRead(pin);
  return sum >> 1;
}

void readButtons() {                       // a change counts after 3 equal readings (30 ms)
  for (uint8_t i = 0; i < 5; i++) {
    bool down = !digitalRead(BTN[i]);
    if (down == bool(btnState & (1 << i))) btnCount[i] = 0;
    else if (++btnCount[i] >= 3) { btnState ^= 1 << i; btnCount[i] = 0; }
  }
}

void readPc() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      rx[rxLen] = 0;
      if (rx[0] == '1' || rx[0] == '2') lcdLine(rx[0] - '1', rx + 1);
      if (rx[0] == '1' || rx[0] == '2' || rx[0] == 'H') { lastPc = millis(); waiting = false; }
      if (rx[0] == 'H') {
        Serial.print(F("I,launch_box_1,lcd="));
        if (i2cAddr) { Serial.print(F("i2c 0x")); Serial.println(i2cAddr, HEX); } else Serial.println(F("pins"));
      }
      rxLen = 0;
    } else if (c != '\r' && rxLen < sizeof(rx) - 1) rx[rxLen++] = c;
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 5; i++) pinMode(BTN[i], INPUT_PULLUP);
  lcdBegin();
  lcdLine(0, "LAUNCH BOX");
  lcdLine(1, "starting");
}

void loop() {
  readPc();
  if (millis() - lastSend >= 10) {
    lastSend = millis();
    readButtons();
    uint16_t v[5];
    for (uint8_t i = 0; i < 5; i++) v[i] = readAxis(AXIS[i]);
    char s[48];
    snprintf_P(s, sizeof s, PSTR("S,%u,%u,%u,%u,%u,%u"), v[0], v[1], v[2], v[3], v[4], btnState);
    uint8_t cs = 0;
    for (char *p = s; *p; p++) cs ^= *p;
    Serial.print(s); Serial.print('*');
    if (cs < 16) Serial.print('0');
    Serial.println(cs, HEX);
  }
  if (!waiting && millis() - lastPc > 3000) {
    waiting = true;
    lcdLine(0, "LAUNCH BOX");
    lcdLine(1, "waiting for PC");
  }
}
