#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <esp_system.h>
#include <string.h>

#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_CDC_ON_BOOT) && !ARDUINO_USB_CDC_ON_BOOT
#warning "For ESP32-S3 USB boards, enable Tools > USB CDC On Boot > Enabled to see Serial Monitor output."
#endif

static const int LCD_BL = 46;
static const int TP_SDA = 42;
static const int TP_SCL = 41;
static const int TP_RST = 47;
static const int TP_INT = 48;
static const uint8_t AXS5106L_ADDR = 0x63;

Arduino_DataBus *bus = new Arduino_ESP32SPI(45, 21, 38, 39);

Arduino_GFX *gfx = new Arduino_ST7789(
  bus,
  40,
  2,
  false,
  172,
  320,
  34,
  0,
  34,
  0
);

static const int SCREEN_W = 172;
static const int GRID_X = 4;
static const int GRID_Y = 100;
static const int CELL = 38;
static const int GAP = 4;

static const uint16_t COLOR_BG = 0xEF5B;
static const uint16_t COLOR_PANEL = 0xC4D6;
static const uint16_t COLOR_TEXT = 0x39E7;
static const uint16_t COLOR_LIGHT_TEXT = 0xFFFF;
static const uint16_t COLOR_EMPTY = 0xD69A;
static const uint16_t COLOR_GREEN = 0x07E0;
static const uint16_t COLOR_RED = 0xF800;

static uint16_t board[4][4];
static uint32_t score = 0;
static bool won = false;
static bool gameOver = false;
static bool touchDown = false;
static volatile bool touchIrq = false;
static bool touchDetected = false;
static int startX = 0;
static int startY = 0;
static uint32_t lastMoveMs = 0;
static uint32_t lastTouchSeenMs = 0;

enum Direction {
  DIR_UP,
  DIR_DOWN,
  DIR_LEFT,
  DIR_RIGHT
};

struct TouchPoint {
  bool touched;
  uint16_t x;
  uint16_t y;
};

static void fixMirrorDirection() {
  bus->beginWrite();
  bus->writeC8D8(0x36, 0x80);
  bus->endWrite();
}

static uint16_t tileColor(uint16_t value) {
  switch (value) {
    case 0: return COLOR_EMPTY;
    case 2: return 0xEF7D;
    case 4: return 0xE73B;
    case 8: return 0xFBAE;
    case 16: return 0xFACC;
    case 32: return 0xF9C8;
    case 64: return 0xF8E4;
    case 128: return 0xEE4F;
    case 256: return 0xEE2A;
    case 512: return 0xEDE6;
    case 1024: return 0xE5A0;
    case 2048: return 0xFD20;
    default: return 0x4D3F;
  }
}

static void centerText(const char *text, int x, int y, int w, int h, uint16_t color, uint8_t size) {
  int16_t x1, y1;
  uint16_t tw, th;
  gfx->setTextSize(size);
  gfx->getTextBounds(text, 0, 0, &x1, &y1, &tw, &th);
  gfx->setTextColor(color);
  gfx->setCursor(x + (w - tw) / 2, y + (h - th) / 2);
  gfx->print(text);
}

static void drawTile(int row, int col) {
  int x = GRID_X + col * (CELL + GAP);
  int y = GRID_Y + row * (CELL + GAP);
  uint16_t value = board[row][col];

  gfx->fillRoundRect(x, y, CELL, CELL, 5, tileColor(value));
  if (value == 0) return;

  char text[8];
  snprintf(text, sizeof(text), "%u", value);
  centerText(text, x, y, CELL, CELL, value <= 4 ? COLOR_TEXT : COLOR_LIGHT_TEXT, value < 128 ? 2 : 1);
}

static void drawBoard() {
  gfx->fillScreen(COLOR_BG);
  gfx->setTextColor(COLOR_TEXT);
  gfx->setTextSize(3);
  gfx->setCursor(8, 12);
  gfx->print("2048");

  gfx->fillRoundRect(88, 10, 76, 38, 5, COLOR_PANEL);
  gfx->setTextSize(1);
  gfx->setTextColor(COLOR_LIGHT_TEXT);
  gfx->setCursor(104, 15);
  gfx->print("SCORE");
  char scoreText[12];
  snprintf(scoreText, sizeof(scoreText), "%lu", static_cast<unsigned long>(score));
  centerText(scoreText, 88, 25, 76, 20, COLOR_LIGHT_TEXT, 1);

  gfx->setTextColor(COLOR_TEXT);
  gfx->setCursor(9, 64);
  gfx->print(touchDetected ? "Swipe to move" : "Touch not found");
  gfx->setCursor(9, 78);
  gfx->print("Tap after game over to restart");

  gfx->fillRoundRect(0, GRID_Y - GAP, SCREEN_W, 4 * CELL + 5 * GAP, 7, COLOR_PANEL);
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) drawTile(r, c);
  }

  if (won) {
    gfx->fillRoundRect(8, 272, 156, 38, 6, COLOR_GREEN);
    centerText("2048!", 8, 272, 156, 38, COLOR_LIGHT_TEXT, 2);
  } else if (gameOver) {
    gfx->fillRoundRect(8, 272, 156, 38, 6, COLOR_RED);
    centerText("GAME OVER", 8, 272, 156, 38, COLOR_LIGHT_TEXT, 2);
  }
}

static bool hasEmptyCell() {
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      if (board[r][c] == 0) return true;
    }
  }
  return false;
}

static bool canMove() {
  if (hasEmptyCell()) return true;
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      if (r < 3 && board[r][c] == board[r + 1][c]) return true;
      if (c < 3 && board[r][c] == board[r][c + 1]) return true;
    }
  }
  return false;
}

static void addRandomTile() {
  int empties = 0;
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      if (board[r][c] == 0) empties++;
    }
  }
  if (empties == 0) return;

  int pick = random(empties);
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      if (board[r][c] == 0) {
        if (pick == 0) {
          board[r][c] = random(10) == 0 ? 4 : 2;
          return;
        }
        pick--;
      }
    }
  }
}

static void resetGame() {
  memset(board, 0, sizeof(board));
  score = 0;
  won = false;
  gameOver = false;
  addRandomTile();
  addRandomTile();
  drawBoard();
}

static bool compressLine(uint16_t line[4]) {
  uint16_t original[4];
  memcpy(original, line, sizeof(original));

  uint16_t out[4] = {0, 0, 0, 0};
  int pos = 0;
  for (int i = 0; i < 4; i++) {
    if (line[i] != 0) out[pos++] = line[i];
  }

  for (int i = 0; i < 3; i++) {
    if (out[i] != 0 && out[i] == out[i + 1]) {
      out[i] *= 2;
      score += out[i];
      if (out[i] == 2048) won = true;
      for (int j = i + 1; j < 3; j++) out[j] = out[j + 1];
      out[3] = 0;
    }
  }

  memcpy(line, out, sizeof(out));
  return memcmp(original, line, sizeof(original)) != 0;
}

static bool moveBoard(Direction dir) {
  if (gameOver) {
    resetGame();
    return true;
  }

  bool changed = false;
  uint16_t line[4];

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      switch (dir) {
        case DIR_LEFT: line[j] = board[i][j]; break;
        case DIR_RIGHT: line[j] = board[i][3 - j]; break;
        case DIR_UP: line[j] = board[j][i]; break;
        case DIR_DOWN: line[j] = board[3 - j][i]; break;
      }
    }

    changed = compressLine(line) || changed;

    for (int j = 0; j < 4; j++) {
      switch (dir) {
        case DIR_LEFT: board[i][j] = line[j]; break;
        case DIR_RIGHT: board[i][3 - j] = line[j]; break;
        case DIR_UP: board[j][i] = line[j]; break;
        case DIR_DOWN: board[3 - j][i] = line[j]; break;
      }
    }
  }

  if (changed) {
    addRandomTile();
    gameOver = !canMove();
    drawBoard();
  }
  return changed;
}

static void touchReset() {
  pinMode(TP_RST, OUTPUT);
  pinMode(TP_INT, INPUT_PULLUP);
  digitalWrite(TP_RST, LOW);
  delay(200);
  digitalWrite(TP_RST, HIGH);
  delay(300);
}

static void IRAM_ATTR touchIntCb() {
  touchIrq = true;
}

static bool touchI2CRead(uint8_t reg, uint8_t *data, uint8_t len) {
  Wire.beginTransmission(AXS5106L_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;

  int readCount = Wire.requestFrom(static_cast<int>(AXS5106L_ADDR), static_cast<int>(len));
  if (readCount != len) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (uint8_t i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

static bool touchReadId() {
  uint8_t data[3] = {0};
  if (!touchI2CRead(0x08, data, sizeof(data))) return false;
  Serial.printf("AXS5106L ID: %02X %02X %02X\n", data[0], data[1], data[2]);
  return true;
}

static bool readTouchRaw(TouchPoint &point) {
  uint8_t data[14] = {0};
  if (!touchI2CRead(0x01, data, sizeof(data))) {
    point.touched = false;
    return false;
  }

  uint8_t touches = data[1] & 0x0F;
  if (touches == 0) {
    point.touched = false;
    return true;
  }

  point.touched = true;
  point.x = ((static_cast<uint16_t>(data[2]) & 0x0F) << 8) | data[3];
  point.y = ((static_cast<uint16_t>(data[4]) & 0x0F) << 8) | data[5];
  return true;
}

static Direction directionFromSwipe(int dx, int dy) {
  if (abs(dx) > abs(dy)) return dx > 0 ? DIR_RIGHT : DIR_LEFT;
  return dy > 0 ? DIR_UP : DIR_DOWN;
}

static void handleTouch() {
  if (!(touchIrq || touchDown)) return;
  touchIrq = false;

  TouchPoint point;
  if (!readTouchRaw(point)) {
    if (touchDown && millis() - lastTouchSeenMs > 350) touchDown = false;
    return;
  }

  if (point.touched && !touchDown) {
    touchDown = true;
    startX = point.x;
    startY = point.y;
    lastTouchSeenMs = millis();
    if (gameOver) {
      resetGame();
      touchDown = false;
    }
    return;
  }

  if (!point.touched) {
    if (touchDown && millis() - lastTouchSeenMs > 250) touchDown = false;
    return;
  }

  lastTouchSeenMs = millis();

  if (millis() - lastMoveMs < 180) return;
  int dx = static_cast<int>(point.x) - startX;
  int dy = static_cast<int>(point.y) - startY;
  if (abs(dx) < 35 && abs(dy) < 35) return;

  if (moveBoard(directionFromSwipe(dx, dy))) {
    lastMoveMs = millis();
    touchDown = false;
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  if (!gfx->begin()) Serial.println("gfx->begin() failed");
  fixMirrorDirection();

  Wire.begin(TP_SDA, TP_SCL);
  Wire.setClock(400000);
  touchReset();
  touchDetected = touchReadId();
  attachInterrupt(digitalPinToInterrupt(TP_INT), touchIntCb, FALLING);

  randomSeed(esp_random());
  resetGame();
}

void loop() {
  handleTouch();
  delay(12);
}
