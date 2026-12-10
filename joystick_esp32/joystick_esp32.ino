// ცის ომი 1944 — ESP32 ჯოისტიკი (USB კაბელით, Serial 115200)
// MPU-6050:  VCC->3.3V  GND->GND  SCL->GPIO16  SDA->GPIO4
// KY-023:    +5V->3.3V  GND->GND  VRx->GPIO2  VRy->GPIO15  SW->GPIO21 (ბომბი)
//   (VRx/VRy მხოლოდ ანალოგურ პინებზე მუშაობს: 32-39, ასევე 15 (WiFi გამორთულია). პინი 22 ანალოგური არ არის!)
// ღილაკები (მეორე ფეხი GND-ზე):  დამიზნება GPIO19,  სროლა GPIO17,  უკან გახედვა GPIO18
//
// დამატებითი ბიბლიოთეკა არ სჭირდება. Arduino IDE: Board = "ESP32 Dev Module".
// ჩართვისას 1-2 წამი ჯოისტიკი გაუნძრევლად და სწორად გეჭიროს (კალიბრაცია).
//
// კომპიუტერს უგზავნის წამში 125-ჯერ:  J,x,y,sw,aim,pitch,roll,rawX,rawY,mpuOk,fire,back
//   x,y   : -1000..1000   sw,aim,fire,back : 0/1   pitch,roll : გრადუსები

#include <Wire.h>

// ---- პინები ----
const int PIN_VRX = 2, PIN_VRY = 15, PIN_SW = 21;
const int PIN_AIM = 19, PIN_FIRE = 17, PIN_BACK = 18;
const int PIN_SDA = 4, PIN_SCL = 16;

// ---- თუ რომელიმე ღერძი უკუღმა მუშაობს, აქ შეცვალე ----
const bool INVERT_X     = false;  // ჯოისტიკი მარცხნივ/მარჯვნივ
const bool INVERT_Y     = false;  // ჯოისტიკი წინ/უკან (წინ = დადებითი)
const bool SWAP_XY      = true;   // თუ ჯოისტიკი 90°-ით მობრუნებულია
const bool INVERT_PITCH = true;   // დახრა წინ/უკან
const bool INVERT_ROLL  = false;  // დახრა მარცხნივ/მარჯვნივ
const bool SWAP_TILT    = false;  // თუ MPU 90°-ით მობრუნებულია დაფაზე

uint8_t MPU = 0x68;
int modeSW = 0, modeAIM = 0, modeFIRE = 0, modeBACK = 0;      // 0: უცნობი (ორივენაირად ვამოწმებ)  1: დაჭერა=GND  2: დაჭერა=3.3V
unsigned long lastMpuTry = 0;
bool mpuOk = false;
float gbx = 0, gby = 0, gbz = 0, rgx = 0, rgy = 0, rgz = 0;           // გიროსკოპის წანაცვლება
float pitch = 0, roll = 0;
int cx = 2048, cy = 2048;          // ჯოისტიკის ცენტრი
unsigned long lastUs = 0, lastSend = 0;

bool mpuRead(int16_t *v) {         // ax ay az temp gx gy gz
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) { int hi = Wire.read(), lo = Wire.read(); v[i] = (int16_t)((hi << 8) | lo); }
  return true;
}

// პლატის დამაგრება: თუ თითქმის ვერტიკალურად დგას (სიმძიმე X ღერძზეა), კუთხეებს სხვანაირად ვითვლი,
// თორემ გვერდზე დახრა ძალიან არაზუსტი გამოდის
bool mountSet = false, mountX = false; float mountS = 1;
void detectMount(const int16_t *v) { mountX = abs(v[0]) > 11500; mountS = v[0] >= 0 ? 1 : -1; mountSet = true; }

void accAngles(const int16_t *v, float &p, float &r) {
  float ax = v[0], ay = v[1], az = v[2];
  if (mountX) { r = atan2f(mountS * ay, mountS * ax) * 57.2958f; p = atan2f(mountS * az, mountS * ax) * 57.2958f; return; }
  r = atan2f(ay, az) * 57.2958f;
  p = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;
}

// ღილაკი მუშაობს ორივე შეერთებით: მეორე ფეხი GND-ზე ან 3.3V-ზე
int btnMode(int pin) {
  pinMode(pin, INPUT_PULLUP);   delay(5); int u = digitalRead(pin);
  pinMode(pin, INPUT_PULLDOWN); delay(5); int d = digitalRead(pin);
  if (u == HIGH && d == HIGH) { pinMode(pin, INPUT_PULLUP);   return 1; }  // გარე pull-up
  if (u == LOW  && d == LOW)  { pinMode(pin, INPUT_PULLDOWN); return 2; }  // გარე pull-down
  return 0;
}
bool btn(int pin, int mode) {
  if (mode == 1) return digitalRead(pin) == LOW;
  if (mode == 2) return digitalRead(pin) == HIGH;
  pinMode(pin, INPUT_PULLUP);   delayMicroseconds(80); bool a = digitalRead(pin) == LOW;
  pinMode(pin, INPUT_PULLDOWN); delayMicroseconds(80); bool b = digitalRead(pin) == HIGH;
  return a || b;
}

bool mpuInit() {
  for (int k = 0; k < 2; k++) {
    MPU = k ? 0x69 : 0x68;
    Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0x00);   // გაღვიძება
    if (Wire.endTransmission() == 0) {
      delay(30);
      Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(0x02); Wire.endTransmission(); // ფილტრი 44Hz
      Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // გირო ±500°/წმ
      Wire.beginTransmission(MPU); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission(); // აქს. ±2g
      return true;
    }
  }
  return false;
}

// I2C ავტოძებნა: ცდის SDA/SCL-ს ორივე თანმიმდევრობით და ბეჭდავს რა იპოვა
bool busSwap = false;
bool busTry(bool swp) {
  Wire.end();
  Wire.begin(swp ? PIN_SCL : PIN_SDA, swp ? PIN_SDA : PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(20);
  delay(20);
  Serial.printf("#I2C SDA=%d SCL=%d:", swp ? PIN_SCL : PIN_SDA, swp ? PIN_SDA : PIN_SCL);
  int n = 0;
  for (int a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; } }
  Serial.println(n ? "" : " nothing");
  busSwap = swp;
  return mpuInit();
}

int axis(int raw, int c) {
  int d = raw - c;
  const int dead = 120;
  if (abs(d) < dead) return 0;
  float span = d > 0 ? (4095 - c - dead) : (c - dead);
  if (span < 200) span = 200;
  int o = (int)((abs(d) - dead) / span * 1000.0f);
  if (o > 1000) o = 1000;
  return d > 0 ? o : -o;
}

void setup() {
  Serial.begin(115200);
  delay(150);
  modeSW = btnMode(PIN_SW);
  modeAIM = btnMode(PIN_AIM);
  modeFIRE = btnMode(PIN_FIRE);
  modeBACK = btnMode(PIN_BACK);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VRX, ADC_11db);
  analogSetPinAttenuation(PIN_VRY, ADC_11db);

  pinMode(PIN_SDA, INPUT); pinMode(PIN_SCL, INPUT); delay(5);
  Serial.printf("#PINS idle: SDA%d=%d SCL%d=%d SW=%d AIM=%d FIRE=%d BACK=%d\n", PIN_SDA, digitalRead(PIN_SDA), PIN_SCL, digitalRead(PIN_SCL), digitalRead(PIN_SW), digitalRead(PIN_AIM), digitalRead(PIN_FIRE), digitalRead(PIN_BACK));
  mpuOk = busTry(false);
  if (!mpuOk) mpuOk = busTry(true);
  if (!mpuOk) Serial.println("#MPU-6050 ვერ მოიძებნა - შეამოწმე SDA/SCL/VCC");
  delay(200);

  // კალიბრაცია: ჯოისტიკის ცენტრი + გიროს წანაცვლება
  long sx = 0, sy = 0; double sgx = 0, sgy = 0, sgz = 0; int n = 0, ng = 0;
  int16_t v[7];
  for (int i = 0; i < 300; i++) {
    sx += analogRead(PIN_VRX); sy += analogRead(PIN_VRY); n++;
    if (mpuOk && mpuRead(v)) { if (!mountSet) detectMount(v); sgx += v[4]; sgy += v[5]; sgz += v[6]; ng++; if (i == 299) accAngles(v, pitch, roll); }
    delay(3);
  }
  cx = sx / n; cy = sy / n;
  if (ng) { gbx = sgx / ng; gby = sgy / ng; gbz = sgz / ng; }
  lastUs = micros();
  Serial.println("#READY");
}

void loop() {
  unsigned long now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.05f) dt = 0.05f;

  int16_t v[7];
  if (!mpuOk && millis() - lastMpuTry > 1000) { lastMpuTry = millis(); mpuOk = busTry(!busSwap); }
  if (mpuOk && mpuRead(v)) {
    if (!mountSet) { detectMount(v); accAngles(v, pitch, roll); }
    float ap, ar; accAngles(v, ap, ar);
    float gx = (v[4] - gbx) / 65.5f, gy = (v[5] - gby) / 65.5f; rgx = gx; rgy = gy; rgz = (v[6] - gbz) / 65.5f;   // °/წმ
    if (mountX) gx = -rgz;                                         // ვერტიკალურ პლატაზე გვერდზე დახრა Z ღერძის გარშემოა
    roll  = 0.96f * (roll  + gx * dt) + 0.04f * ar;                // კომპლემენტარული ფილტრი
    pitch = 0.96f * (pitch + gy * dt) + 0.04f * ap;
  }

  if (millis() - lastSend >= 8) {
    lastSend = millis();
    int rx = analogRead(PIN_VRX), ry = analogRead(PIN_VRY);
    int x = axis(rx, cx), y = axis(ry, cy);
    if (SWAP_XY) { int t = x; x = y; y = t; }
    if (INVERT_X) x = -x;
    if (INVERT_Y) y = -y;
    float p = pitch, r = roll;
    if (SWAP_TILT) { float t = p; p = r; r = t; }
    if (INVERT_PITCH) p = -p;
    if (INVERT_ROLL) r = -r;
    Serial.printf("J,%d,%d,%d,%d,%.1f,%.1f,%d,%d,%d,%d,%d,%.0f,%.0f,%.0f\n", x, y,
                  btn(PIN_SW, modeSW) ? 1 : 0, btn(PIN_AIM, modeAIM) ? 1 : 0, p, r, rx, ry, mpuOk ? 1 : 0,
                  btn(PIN_FIRE, modeFIRE) ? 1 : 0, btn(PIN_BACK, modeBACK) ? 1 : 0, rgx, rgy, rgz);
  }
  delayMicroseconds(300);
}
