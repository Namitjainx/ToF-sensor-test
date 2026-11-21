#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <Protocentral_TMF8829.h>
#include "secrets.h"

#define PIN_SDA 8
#define PIN_SCL 9
#define I2C_HZ_DEFAULT 100000

#define BMI_A 0x68
#define BMI_B 0x69
#define TMF_ADDR 0x41

#define SEND_HZ 20
#define UDP_PERIOD_MS (1000 / SEND_HZ)
#define UDP_TOTAL_FULL (SEND_HZ * 600UL)   // 10 min
#define UDP_TOTAL_QUICK (SEND_HZ * 30UL)   // 30 s

// BMI323: ACC_CONF/GYR_CONF 0x4028 = normal mode, 100 Hz, accel +-8 g, gyro +-500 dps
// Verify bit layout against BMI323 datasheet. Static test validates the scale.
#define BMI_CONF 0x4028
#define ACC_LSB_PER_G 4096.0f
#define GYR_LSB_PER_DPS 65.536f

TMF8829 tof;
Preferences prefs;
WiFiUDP udp;
IPAddress laptop;

enum Mode { IDLE, TOF_LOG, IMU_LOG, UDP_RUN };
Mode mode = IDLE;

struct __attribute__((packed)) Pkt {
  uint32_t seq, t_ms, tof_frame;
  uint16_t tof_centre_mm, tof_min_mm;   // 0xFFFF = no valid zone
  float ax, ay, az, gx, gy, gz;         // g, deg/s
};

static tmf8829_frame_t frame;           // static: too big for loop stack
uint8_t bmiAddr = 0;
bool tofOk = false;
float ax, ay, az, gx, gy, gz;
uint16_t tofCentre = 0xFFFF, tofMin = 0xFFFF;
uint32_t tofFrames = 0;
uint32_t seqNo = 0, udpTotal = 0, nextSend = 0, sendFail = 0, lastImu = 0;

static bool probe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

// BMI323 I2C read: 2 dummy bytes, then 16-bit words LSB first
static bool bmiRead(uint8_t reg, uint16_t *buf, uint8_t n) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  int need = 2 + 2 * n;
  if (Wire.requestFrom((int)bmiAddr, need) != need) return false;
  Wire.read(); Wire.read();
  for (uint8_t i = 0; i < n; i++) {
    uint8_t lo = Wire.read(), hi = Wire.read();
    buf[i] = (hi << 8) | lo;
  }
  return true;
}

static bool bmiWrite(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg);
  Wire.write(v & 0xFF);
  Wire.write(v >> 8);
  return Wire.endTransmission() == 0;
}

static bool bmiInit() {
  bmiWrite(0x7E, 0xDEAF);          // soft reset
  delay(50);
  uint16_t id;
  bmiRead(0x00, &id, 1);           // dummy read locks I2C mode
  if (!bmiRead(0x00, &id, 1)) return false;
  Serial.printf("BMI323 @0x%02X chip_id=0x%04X\n", bmiAddr, id);
  if ((id & 0xFF) != 0x43) return false;
  if (!bmiWrite(0x20, BMI_CONF)) return false;   // ACC_CONF
  if (!bmiWrite(0x21, BMI_CONF)) return false;   // GYR_CONF
  delay(50);
  return true;
}

static bool bmiSample() {
  uint16_t r[6];
  if (!bmiRead(0x03, r, 6)) return false;        // ACC XYZ, GYR XYZ
  ax = (int16_t)r[0] / ACC_LSB_PER_G;
  ay = (int16_t)r[1] / ACC_LSB_PER_G;
  az = (int16_t)r[2] / ACC_LSB_PER_G;
  gx = (int16_t)r[3] / GYR_LSB_PER_DPS;
  gy = (int16_t)r[4] / GYR_LSB_PER_DPS;
  gz = (int16_t)r[5] / GYR_LSB_PER_DPS;
  return true;
}

static void tofPoll() {
  if (!tofOk || !tof.dataReady()) return;
  if (tof.readFrame(&frame) != TMF8829_OK) return;
  tofFrames++;
  uint8_t cx = frame.cols / 2, cy = frame.rows / 2;
  uint32_t sum = 0; uint8_t n = 0; uint16_t mn = 0xFFFF;
  for (uint8_t y = 0; y < frame.rows; y++) {
    for (uint8_t x = 0; x < frame.cols; x++) {
      if (!frame.isValidAt(x, y)) continue;
      uint32_t d = (uint32_t)frame.distanceMmAt(x, y);
      if (d < mn) mn = d;
      if ((x == cx - 1 || x == cx) && (y == cy - 1 || y == cy)) { sum += d; n++; }
    }
  }
  tofCentre = n ? (uint16_t)(sum / n) : 0xFFFF;   // mean of central 2x2 zones
  tofMin = mn;
  if (mode == TOF_LOG) {
    if (n) Serial.printf("%lu,%lu,%u,%u\n", (unsigned long)millis(),
                         (unsigned long)tofFrames, tofCentre, n);
    else   Serial.printf("%lu,%lu,nan,0\n", (unsigned long)millis(),
                         (unsigned long)tofFrames);
  }
}

static void imuWindow(bool dynamic) {
  Serial.println(dynamic ? "DYNAMIC: rotate NOW for 5 s" : "STATIC: keep still 5 s");
  double sa = 0, sx = 0, sy = 0, sz = 0;
  float peak = 0, amin = 99, amax = 0;
  uint32_t n = 0, t0 = millis(), last = 0;
  while (millis() - t0 < 5000) {
    tofPoll();
    if (millis() - last >= 10) {
      last = millis();
      if (bmiSample()) {
        float am = sqrtf(ax*ax + ay*ay + az*az);
        float gm = sqrtf(gx*gx + gy*gy + gz*gz);
        sa += am; sx += gx; sy += gy; sz += gz; n++;
        if (gm > peak) peak = gm;
        if (am < amin) amin = am;
        if (am > amax) amax = am;
      }
    }
  }
  if (!n) { Serial.println("IMU read FAIL"); return; }
  float am = sa / n, mx = sx / n, my = sy / n, mz = sz / n;
  if (!dynamic) {
    bool okA = fabsf(am - 1.0f) <= 0.1f;
    bool okG = fabsf(mx) < 3 && fabsf(my) < 3 && fabsf(mz) < 3;  // "near zero" = <3 dps, my choice
    Serial.printf("STATIC n=%lu |a|=%.3f g (min %.3f max %.3f) gyro mean=%.2f,%.2f,%.2f dps  accel %s gyro %s\n",
                  (unsigned long)n, am, amin, amax, mx, my, mz,
                  okA ? "PASS" : "FAIL", okG ? "PASS" : "FAIL");
  } else {
    Serial.printf("DYNAMIC n=%lu peak_gyro=%.1f dps  %s\n", (unsigned long)n, peak,
                  peak > 60 ? "ABOVE 60" : "BELOW 60");
  }
}

static void printHelp() {
  Serial.println(F("cmds: h help | s status | r reset T1 counters | 1 i2c 100k | 4 i2c 400k"));
  Serial.println(F("      t tof csv | g imu csv | c static imu | d dynamic imu"));
  Serial.println(F("      u udp 10min | U udp 30s | x stop"));
}



void setup() {
  Serial.begin(115200);
  delay(1500);
  prefs.begin("t1", false);
  uint32_t boot = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", boot);
  Serial.printf("\n=== boot #%lu ===\n", (unsigned long)boot);

  bool okWifi = false, okBmi = false, okTmf = false, okFw = false;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(200);

  Serial.println("WiFi scan:");
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++)
    Serial.printf("  [%s] ch%d rssi=%d enc=%d\n", WiFi.SSID(i).c_str(),
                  WiFi.channel(i), WiFi.RSSI(i), (int)WiFi.encryptionType(i));
  if (n <= 0) Serial.println("  none found");

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  okWifi = WiFi.status() == WL_CONNECTED;
  if (okWifi) {
    WiFi.setSleep(false);
    Serial.printf("WiFi OK ip=%s rssi=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.printf("WiFi FAIL status=%d\n", (int)WiFi.status());
  }
  laptop.fromString(LAPTOP_IP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ_DEFAULT);
  Serial.println("I2C scan:");
  for (uint8_t a = 1; a < 127; a++)
    if (probe(a)) Serial.printf("  found 0x%02X\n", a);

  bmiAddr = probe(BMI_A) ? BMI_A : probe(BMI_B) ? BMI_B : 0;
  okBmi = bmiAddr && bmiInit();
  Serial.printf("BMI323 %s\n", okBmi ? "OK" : "FAIL");

  okTmf = probe(TMF_ADDR);
  Serial.printf("TMF8829 ack 0x%02X: %s\n", TMF_ADDR, okTmf ? "OK" : "FAIL");
  if (okTmf && tof.begin()) {
    tof.loadFirmware();
    tof.setMeasurementMode(TMF8829_MODE_8X8);
    tof.startMeasurement();
    tofOk = true;
    uint32_t t1 = millis();
    while (millis() - t1 < 3000 && !okFw) {
      if (tof.dataReady() && tof.readFrame(&frame) == TMF8829_OK) okFw = true;
      delay(5);
    }
  }
  Serial.printf("TMF8829 FW load + frame: %s\n", okFw ? "OK" : "FAIL");

  bool pass = okWifi && okBmi && okTmf && okFw;
  uint32_t passes = prefs.getUInt("pass", 0) + (pass ? 1 : 0);
  prefs.putUInt("pass", passes);
  Serial.printf("RESULT boot=%lu %s (pass count %lu)\n", (unsigned long)boot,
                pass ? "PASS" : "FAIL", (unsigned long)passes);
  printHelp();
}

void loop() {
  tofPoll();

  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'h': printHelp(); break;
      case 's':
        Serial.printf("wifi=%d ip=%s rssi=%d tofFrames=%lu\n", WiFi.status() == WL_CONNECTED,
                      WiFi.localIP().toString().c_str(), WiFi.RSSI(), (unsigned long)tofFrames);
        break;
      case 'r': prefs.putUInt("boot", 0); prefs.putUInt("pass", 0); Serial.println("counters reset"); break;
      case '1': Wire.setClock(100000); Serial.println("I2C 100k"); break;
      case '4': Wire.setClock(400000); Serial.println("I2C 400k"); break;
      case 't': Serial.println("ms,frame,centre_mm,nvalid"); mode = TOF_LOG; break;
      case 'g': Serial.println("ms,ax,ay,az,amag,gx,gy,gz,gmag"); mode = IMU_LOG; break;
      case 'c': mode = IDLE; imuWindow(false); break;
      case 'd': mode = IDLE; imuWindow(true); break;
      case 'u': case 'U':
        udpTotal = (c == 'u') ? UDP_TOTAL_FULL : UDP_TOTAL_QUICK;
        seqNo = 0; sendFail = 0; nextSend = millis(); mode = UDP_RUN;
        Serial.printf("UDP start total=%lu rate=%d Hz -> %s:%d\n",
                      (unsigned long)udpTotal, SEND_HZ, LAPTOP_IP, UDP_PORT);
        break;
      case 'x': mode = IDLE; Serial.println("stopped"); break;
      default: break;
    }
  }

  if ((mode == IMU_LOG || mode == UDP_RUN) && millis() - lastImu >= 10) {
    lastImu = millis();
    if (bmiSample() && mode == IMU_LOG) {
      Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f\n", (unsigned long)millis(),
                    ax, ay, az, sqrtf(ax*ax + ay*ay + az*az),
                    gx, gy, gz, sqrtf(gx*gx + gy*gy + gz*gz));
    }
  }

  if (mode == UDP_RUN) {
    uint32_t now = millis();
    if ((int32_t)(now - nextSend) >= 0) {
      nextSend += UDP_PERIOD_MS;
      if ((int32_t)(now - nextSend) > 200) nextSend = now + UDP_PERIOD_MS;
      Pkt p = { seqNo, now, tofFrames, tofCentre, tofMin, ax, ay, az, gx, gy, gz };
      udp.beginPacket(laptop, UDP_PORT);
      udp.write((const uint8_t *)&p, sizeof(p));
      if (!udp.endPacket()) sendFail++;
      seqNo++;
      if (seqNo >= udpTotal) {
        mode = IDLE;
        Serial.printf("UDP DONE sent=%lu fail=%lu\n", (unsigned long)seqNo, (unsigned long)sendFail);
      }
    }
  }
}