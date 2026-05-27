#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <math.h>

#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_CDC_ON_BOOT) && !ARDUINO_USB_CDC_ON_BOOT
#warning "For ESP32-S3 USB boards, enable Tools > USB CDC On Boot > Enabled to see Serial Monitor output."
#endif

static const int LCD_BL = 46;
static const int QMI_I2C_SDA = 48; // Internal board I2C, not exposed on the pin header.
static const int QMI_I2C_SCL = 47;
static const int MPU_I2C_SDA = 2;  // External MPU6050 wiring: use exposed header GPIO2/GPIO3.
static const int MPU_I2C_SCL = 3;

static const uint8_t QMI8658_ADDR = 0x6B;
static const uint8_t QMI8658_WHO_AM_I = 0x00;
static const uint8_t QMI8658_REVISION_ID = 0x01;
static const uint8_t QMI8658_CTRL1 = 0x02;
static const uint8_t QMI8658_CTRL2 = 0x03;
static const uint8_t QMI8658_CTRL3 = 0x04;
static const uint8_t QMI8658_CTRL5 = 0x06;
static const uint8_t QMI8658_CTRL6 = 0x07;
static const uint8_t QMI8658_CTRL7 = 0x08;
static const uint8_t QMI8658_AX_L = 0x35;

static const uint8_t MPU6050_ADDR_LOW = 0x68;
static const uint8_t MPU6050_ADDR_HIGH = 0x69;
static const uint8_t MPU6050_SMPLRT_DIV = 0x19;
static const uint8_t MPU6050_CONFIG = 0x1A;
static const uint8_t MPU6050_GYRO_CONFIG = 0x1B;
static const uint8_t MPU6050_ACCEL_CONFIG = 0x1C;
static const uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;
static const uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
static const uint8_t MPU6050_WHO_AM_I = 0x75;

static const float QMI_ACC_SCALE_G = 4.0f / 32768.0f;
static const float QMI_GYRO_SCALE_DPS = 64.0f / 32768.0f;
static const float MPU_ACC_SCALE_G = 1.0f / 8192.0f;  // +/-4 g
static const float MPU_GYRO_SCALE_DPS = 1.0f / 65.5f; // +/-500 dps

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  41 /* DC */,
  42 /* CS */,
  40 /* SCK */,
  45 /* MOSI */
);

Arduino_GFX *gfx = new Arduino_ST7789(
  bus,
  39 /* RST */,
  0 /* rotation */,
  true /* IPS */,
  172 /* width */,
  320 /* height */,
  34 /* col_offset1 */,
  0 /* row_offset1 */,
  34 /* col_offset2 */,
  0 /* row_offset2 */
);

TwoWire MpuWire = TwoWire(1);

static const int SCREEN_W = 172;
static const int SCREEN_H = 320;
static const int GAUGE_CX = 86;
static const int GAUGE_CY = 133;
static const int GAUGE_R = 54;

static const uint16_t COLOR_BG = 0xFFFF;
static const uint16_t COLOR_PANEL = 0xF7BE;
static const uint16_t COLOR_HEADER = 0x034D;
static const uint16_t COLOR_TEXT = 0x034D;
static const uint16_t COLOR_MUTED = 0x9CD3;
static const uint16_t COLOR_BOARD = 0x034D;
static const uint16_t COLOR_SENSOR = 0x07F0;
static const uint16_t COLOR_WARN = 0xF800;
static const uint16_t COLOR_SKIN = 0xFE8F;
static const uint16_t COLOR_HAIR = 0x0000;
static const uint16_t COLOR_CLOTH = 0xEFFF;
static const uint16_t COLOR_LINE = 0xC618;

struct ImuData {
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
};

static bool qmiOk = false;
static bool mpuOk = false;
static uint8_t mpuAddr = MPU6050_ADDR_LOW;
static uint8_t qmiWho = 0;
static uint8_t qmiRev = 0;
static uint8_t mpuWho = 0;
static uint32_t lastDrawMs = 0;

static bool i2cWrite(TwoWire &wire, uint8_t addr, uint8_t reg, uint8_t value) {
  wire.beginTransmission(addr);
  wire.write(reg);
  wire.write(value);
  return wire.endTransmission(true) == 0;
}

static bool i2cRead(TwoWire &wire, uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len) {
  wire.beginTransmission(addr);
  wire.write(reg);
  if (wire.endTransmission(true) != 0) {
    return false;
  }

  int count = wire.requestFrom(static_cast<int>(addr), static_cast<int>(len));
  if (count != len) {
    while (wire.available()) {
      wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    data[i] = wire.read();
  }
  return true;
}

static int16_t le16(const uint8_t *p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[1]) << 8) | p[0]);
}

static int16_t be16(const uint8_t *p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

static bool initQMI8658() {
  if (!i2cRead(Wire, QMI8658_ADDR, QMI8658_WHO_AM_I, &qmiWho, 1)) return false;
  if (!i2cRead(Wire, QMI8658_ADDR, QMI8658_REVISION_ID, &qmiRev, 1)) return false;

  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL1, 0x40)) return false;
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL7, 0x00)) return false;
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL2, 0x10 | 0x05)) return false; // +/-4g, 250Hz
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL3, 0x20 | 0x05)) return false; // +/-64dps, 250Hz
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL5, 0x11)) return false;
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL6, 0x00)) return false;
  if (!i2cWrite(Wire, QMI8658_ADDR, QMI8658_CTRL7, 0x43)) return false;
  delay(20);
  return true;
}

static bool initMPU6050() {
  if (i2cRead(MpuWire, MPU6050_ADDR_LOW, MPU6050_WHO_AM_I, &mpuWho, 1)) {
    mpuAddr = MPU6050_ADDR_LOW;
  } else if (i2cRead(MpuWire, MPU6050_ADDR_HIGH, MPU6050_WHO_AM_I, &mpuWho, 1)) {
    mpuAddr = MPU6050_ADDR_HIGH;
  } else {
    return false;
  }

  if (!i2cWrite(MpuWire, mpuAddr, MPU6050_PWR_MGMT_1, 0x00)) return false;
  delay(100);
  if (!i2cWrite(MpuWire, mpuAddr, MPU6050_SMPLRT_DIV, 0x04)) return false;
  if (!i2cWrite(MpuWire, mpuAddr, MPU6050_CONFIG, 0x03)) return false;
  if (!i2cWrite(MpuWire, mpuAddr, MPU6050_GYRO_CONFIG, 0x08)) return false;  // +/-500 dps
  if (!i2cWrite(MpuWire, mpuAddr, MPU6050_ACCEL_CONFIG, 0x08)) return false; // +/-4 g
  delay(20);
  return true;
}

static bool readQMI8658(ImuData &d) {
  uint8_t buf[12] = {0};
  if (!i2cRead(Wire, QMI8658_ADDR, QMI8658_AX_L, buf, sizeof(buf))) return false;

  d.ax = static_cast<float>(le16(&buf[0])) * QMI_ACC_SCALE_G;
  d.ay = static_cast<float>(le16(&buf[2])) * QMI_ACC_SCALE_G;
  d.az = static_cast<float>(le16(&buf[4])) * QMI_ACC_SCALE_G;
  d.gx = static_cast<float>(le16(&buf[6])) * QMI_GYRO_SCALE_DPS;
  d.gy = static_cast<float>(le16(&buf[8])) * QMI_GYRO_SCALE_DPS;
  d.gz = static_cast<float>(le16(&buf[10])) * QMI_GYRO_SCALE_DPS;
  return true;
}

static bool readMPU6050(ImuData &d) {
  uint8_t buf[14] = {0};
  if (!i2cRead(MpuWire, mpuAddr, MPU6050_ACCEL_XOUT_H, buf, sizeof(buf))) return false;

  d.ax = static_cast<float>(be16(&buf[0])) * MPU_ACC_SCALE_G;
  d.ay = static_cast<float>(be16(&buf[2])) * MPU_ACC_SCALE_G;
  d.az = static_cast<float>(be16(&buf[4])) * MPU_ACC_SCALE_G;
  d.gx = static_cast<float>(be16(&buf[8])) * MPU_GYRO_SCALE_DPS;
  d.gy = static_cast<float>(be16(&buf[10])) * MPU_GYRO_SCALE_DPS;
  d.gz = static_cast<float>(be16(&buf[12])) * MPU_GYRO_SCALE_DPS;
  return true;
}

static float vectorMag(float x, float y, float z) {
  return sqrtf(x * x + y * y + z * z);
}

static float angleBetweenAccel(const ImuData &a, const ImuData &b) {
  float ma = vectorMag(a.ax, a.ay, a.az);
  float mb = vectorMag(b.ax, b.ay, b.az);
  if (ma < 0.05f || mb < 0.05f) return NAN;

  float dot = (a.ax * b.ax + a.ay * b.ay + a.az * b.az) / (ma * mb);
  dot = constrain(dot, -1.0f, 1.0f);
  return acosf(dot) * 180.0f / PI;
}

static bool accelProjection(const ImuData &d, float &x, float &y) {
  float m = sqrtf(d.ax * d.ax + d.ay * d.ay);
  if (m < 0.03f) {
    x = 0.0f;
    y = -1.0f;
    return false;
  }
  x = d.ax / m;
  y = d.ay / m;
  return true;
}

static void drawThickLine(int x0, int y0, int x1, int y1, uint16_t color, int radius) {
  for (int dx = -radius; dx <= radius; dx++) {
    for (int dy = -radius; dy <= radius; dy++) {
      if (dx * dx + dy * dy <= radius * radius) {
        gfx->drawLine(x0 + dx, y0 + dy, x1 + dx, y1 + dy, color);
      }
    }
  }
  gfx->fillCircle(x0, y0, radius, color);
  gfx->fillCircle(x1, y1, radius, color);
}

static void drawArc(int cx, int cy, int radius, float startDeg, float endDeg, uint16_t color) {
  float startRad = startDeg * PI / 180.0f;
  float endRad = endDeg * PI / 180.0f;
  if (endRad < startRad) {
    float temp = startRad;
    startRad = endRad;
    endRad = temp;
  }
  int prevX = cx + static_cast<int>(cosf(startRad) * radius);
  int prevY = cy + static_cast<int>(sinf(startRad) * radius);
  for (float a = startRad + 0.08f; a <= endRad; a += 0.08f) {
    int x = cx + static_cast<int>(cosf(a) * radius);
    int y = cy + static_cast<int>(sinf(a) * radius);
    drawThickLine(prevX, prevY, x, y, color, 2);
    prevX = x;
    prevY = y;
  }
}

static void drawStaticUi() {
  gfx->fillScreen(COLOR_BG);
  gfx->setTextColor(COLOR_TEXT, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(28, 12);
  gfx->print("POSTURE");
  gfx->setTextSize(1);
  gfx->setCursor(34, 35);
  gfx->print("Leg angle monitor");

  gfx->fillRoundRect(8, 55, 156, 163, 6, COLOR_PANEL);
  gfx->drawCircle(GAUGE_CX, GAUGE_CY, GAUGE_R, COLOR_LINE);
  gfx->drawCircle(GAUGE_CX, GAUGE_CY, GAUGE_R - 16, COLOR_LINE);
  gfx->drawLine(GAUGE_CX - GAUGE_R, GAUGE_CY, GAUGE_CX + GAUGE_R, GAUGE_CY, COLOR_LINE);
  gfx->drawLine(GAUGE_CX, GAUGE_CY - GAUGE_R, GAUGE_CX, GAUGE_CY + GAUGE_R, COLOR_LINE);

  gfx->setTextColor(COLOR_MUTED, COLOR_PANEL);
  gfx->setCursor(20, 65);
  gfx->print("0");
  gfx->setCursor(80, 65);
  gfx->print("90");
  gfx->setCursor(145, 65);
  gfx->print("180");

  gfx->fillRoundRect(8, 226, 156, 86, 6, COLOR_PANEL);
}

static void drawMissingSensor() {
  gfx->fillScreen(COLOR_BG);
  gfx->fillRoundRect(8, 74, 156, 140, 7, COLOR_PANEL);
  gfx->setTextColor(COLOR_WARN);
  gfx->setTextSize(2);
  gfx->setCursor(18, 96);
  gfx->print("Sensor");
  gfx->setCursor(18, 120);
  gfx->print("missing");
  gfx->setTextColor(COLOR_MUTED);
  gfx->setTextSize(1);
  gfx->setCursor(18, 154);
  gfx->print(qmiOk ? "QMI8658: ok" : "QMI8658: not found");
  gfx->setCursor(18, 170);
  gfx->print(mpuOk ? "MPU6050: ok" : "MPU6050: not found");
  gfx->setCursor(18, 192);
  gfx->print("MPU SDA2 SCL3 3V3 GND");
}

static void drawGauge(const ImuData &board, const ImuData &sensor, float angleDeg) {
  gfx->fillRoundRect(10, 57, 152, 159, 5, COLOR_PANEL);
  gfx->drawCircle(GAUGE_CX, GAUGE_CY, GAUGE_R, COLOR_LINE);
  gfx->drawCircle(GAUGE_CX, GAUGE_CY, GAUGE_R - 16, COLOR_LINE);
  gfx->drawLine(GAUGE_CX - GAUGE_R, GAUGE_CY, GAUGE_CX + GAUGE_R, GAUGE_CY, COLOR_LINE);
  gfx->drawLine(GAUGE_CX, GAUGE_CY - GAUGE_R, GAUGE_CX, GAUGE_CY + GAUGE_R, COLOR_LINE);
  gfx->setTextColor(COLOR_MUTED, COLOR_PANEL);
  gfx->setTextSize(1);
  gfx->setCursor(20, 65);
  gfx->print("0");
  gfx->setCursor(80, 65);
  gfx->print("90");
  gfx->setCursor(142, 65);
  gfx->print("180");

  float shown = isnan(angleDeg) ? 0.0f : constrain(angleDeg, 0.0f, 180.0f);

  float bx, by, sx, sy;
  accelProjection(board, bx, by);
  accelProjection(sensor, sx, sy);

  float boardDeg = atan2f(-by, bx) * 180.0f / PI;
  float sensorDeg = atan2f(-sy, sx) * 180.0f / PI;
  float diff = sensorDeg - boardDeg;
  while (diff > 180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  float arcEnd = boardDeg + diff;

  drawArc(GAUGE_CX, GAUGE_CY, GAUGE_R - 12, boardDeg, arcEnd, COLOR_SENSOR);

  int bx2 = GAUGE_CX + static_cast<int>(bx * (GAUGE_R - 12));
  int by2 = GAUGE_CY - static_cast<int>(by * (GAUGE_R - 12));
  int sx2 = GAUGE_CX + static_cast<int>(sx * (GAUGE_R - 12));
  int sy2 = GAUGE_CY - static_cast<int>(sy * (GAUGE_R - 12));

  drawThickLine(GAUGE_CX, GAUGE_CY, bx2, by2, COLOR_BOARD, 2);
  drawThickLine(GAUGE_CX, GAUGE_CY, sx2, sy2, COLOR_SENSOR, 2);
  gfx->fillCircle(bx2, by2, 4, COLOR_BOARD);
  gfx->fillCircle(sx2, sy2, 4, COLOR_SENSOR);
  gfx->fillCircle(GAUGE_CX, GAUGE_CY, 5, COLOR_SENSOR);

  char text[18];
  gfx->setTextColor(COLOR_TEXT, COLOR_PANEL);
  gfx->setTextSize(2);
  snprintf(text, sizeof(text), "%5.1f", shown);
  gfx->setCursor(47, 177);
  gfx->print(text);
  gfx->setTextSize(1);
  gfx->print("o");
}

static void printSmallValue(const char *label, float value, int x, int y, uint16_t color) {
  char text[24];
  snprintf(text, sizeof(text), "%s%5.2f", label, value);
  gfx->setTextColor(color, COLOR_PANEL);
  gfx->setTextSize(1);
  gfx->setCursor(x, y);
  gfx->print(text);
}

static void drawValues(const ImuData &board, const ImuData &sensor, float angleDeg) {
  float shown = isnan(angleDeg) ? 0.0f : constrain(angleDeg, 0.0f, 180.0f);
  char angleText[16];
  drawGauge(board, sensor, shown);

  gfx->fillRoundRect(8, 226, 156, 86, 6, COLOR_PANEL);
  gfx->drawLine(18, 268, 154, 268, COLOR_LINE);

  gfx->setTextColor(COLOR_MUTED, COLOR_PANEL);
  gfx->setTextSize(1);
  gfx->setCursor(18, 236);
  gfx->print("CURRENT");
  gfx->setCursor(18, 279);
  gfx->print("TARGET");

  snprintf(angleText, sizeof(angleText), "%5.1f", shown);
  gfx->setTextColor(COLOR_TEXT, COLOR_PANEL);
  gfx->setTextSize(2);
  gfx->setCursor(78, 235);
  gfx->print(angleText);
  gfx->setTextSize(1);
  gfx->print(" deg");

  gfx->setTextColor(COLOR_TEXT, COLOR_PANEL);
  gfx->setTextSize(2);
  gfx->setCursor(90, 278);
  gfx->print("90.0");
  gfx->setTextSize(1);
  gfx->print(" deg");

  gfx->setTextColor(COLOR_MUTED, COLOR_PANEL);
  gfx->setTextSize(1);
  gfx->setCursor(14, 302);
  gfx->print("Q:");
  gfx->print(qmiWho, HEX);
  gfx->print(" M:");
  gfx->print(mpuWho, HEX);
  gfx->print("@");
  gfx->print(mpuAddr, HEX);
  gfx->print("  ");
  gfx->print(millis() / 1000);
  gfx->print("s");

  Serial.printf("angle=%.2f deg | qmi acc %.3f %.3f %.3f | mpu acc %.3f %.3f %.3f\n",
                angleDeg, board.ax, board.ay, board.az, sensor.ax, sensor.ay, sensor.az);
}

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  if (!gfx->begin()) {
    Serial.println("gfx->begin() failed");
  }
  gfx->fillScreen(COLOR_BG);

  Wire.begin(QMI_I2C_SDA, QMI_I2C_SCL);
  Wire.setClock(400000);
  MpuWire.begin(MPU_I2C_SDA, MPU_I2C_SCL);
  MpuWire.setClock(400000);

  qmiOk = initQMI8658();
  mpuOk = initMPU6050();

  Serial.printf("QMI8658 %s WHO=0x%02X REV=0x%02X\n", qmiOk ? "ok" : "missing", qmiWho, qmiRev);
  Serial.printf("MPU6050 %s WHO=0x%02X\n", mpuOk ? "ok" : "missing", mpuWho);

  if (qmiOk && mpuOk) {
    drawStaticUi();
  } else {
    drawMissingSensor();
  }
}

void loop() {
  if (!(qmiOk && mpuOk)) {
    delay(500);
    return;
  }

  if (millis() - lastDrawMs >= 80) {
    ImuData board;
    ImuData sensor;
    if (!readQMI8658(board)) qmiOk = false;
    if (!readMPU6050(sensor)) mpuOk = false;

    if (qmiOk && mpuOk) {
      float angleDeg = angleBetweenAccel(board, sensor);
      drawValues(board, sensor, angleDeg);
    } else {
      drawMissingSensor();
      Serial.println("IMU read failed");
    }
    lastDrawMs = millis();
  }
}
