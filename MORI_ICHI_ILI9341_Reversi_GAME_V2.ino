/*
 * MORI-I REVERSI
 *
 * ESP32-S3 + ILI9341 + XPT2046
 *
 * Features:
 *   - Shared SPI bus for TFT and touch controller
 *   - Four-point touch calibration
 *   - Calibration data stored in ESP32 NVS
 *   - Human versus CPU Reversi
 *   - Human color selection: BLACK / WHITE
 *   - BLACK always moves first
 *   - Minimax search with alpha-beta pruning
 *   - Positional and mobility evaluation
 *   - Three AI levels
 *
 * Developed for ForestDesign MORI-I.
 * GPIO definitions can be changed for other ESP32-S3 boards.
 *
 * Developed with assistance from Microsoft Copilot.
 */

#include <SPI.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// =====================================================
// MORI-I pin assignment
// =====================================================

// Shared SPI
constexpr int PIN_SPI_SCK = 4;
constexpr int PIN_SPI_MOSI = 5;
constexpr int PIN_SPI_MISO = 11;

// TFT
constexpr int PIN_TFT_CS = 8;
constexpr int PIN_TFT_DC = 6;
constexpr int PIN_TFT_RST = 7;
constexpr int PIN_TFT_LED = 1;

// Touch controller
constexpr int PIN_TOUCH_CS = 13;
constexpr int PIN_TOUCH_IRQ = 16;

// =====================================================
// SPI, TFT and touch objects
// =====================================================

SPIClass displaySPI(FSPI);

Adafruit_ILI9341 tft(
  &displaySPI,
  PIN_TFT_DC,
  PIN_TFT_CS,
  PIN_TFT_RST);

XPT2046_Touchscreen touch(
  PIN_TOUCH_CS,
  PIN_TOUCH_IRQ);

Preferences preferences;

// =====================================================
// Screen layout
// =====================================================

constexpr int SCREEN_WIDTH = 320;
constexpr int SCREEN_HEIGHT = 240;

constexpr int BOARD_X = 4;
constexpr int BOARD_Y = 8;

constexpr int CELL_SIZE = 28;
constexpr int BOARD_SIZE = CELL_SIZE * 8;  // 224 pixels

constexpr int PANEL_X = 232;

// =====================================================
// UI buttons
// =====================================================

struct Rect {
  int x;
  int y;
  int w;
  int h;
};

const Rect BUTTON_NEW = { 236, 104, 80, 28 };
const Rect BUTTON_LEVEL = { 236, 138, 80, 28 };
const Rect BUTTON_COLOR = { 236, 172, 80, 28 };
const Rect BUTTON_COM = { 236, 206, 80, 28 };

// =====================================================
// Touch calibration
// =====================================================

constexpr int CAL_MARGIN = 20;
constexpr int MIN_PRESSURE = 200;

// Hold the touch panel during startup to force calibration.
constexpr uint32_t FORCE_CAL_HOLD_MS = 2000;

// Maximum time to wait for touch release.
constexpr uint32_t FORCE_CAL_RELEASE_TIMEOUT_MS = 5000;

int rawXMin = 0;
int rawXMax = 0;
int rawYMin = 0;
int rawYMax = 0;

bool calibrated = false;

// =====================================================
// Reversi definitions
// =====================================================

constexpr int8_t EMPTY = 0;
constexpr int8_t BLACK = 1;
constexpr int8_t WHITE = -1;

// Human and CPU colors are independent of stone values.
int8_t humanPlayer = BLACK;
int8_t cpuPlayer = WHITE;

// BLACK always moves first.
int8_t currentPlayer = BLACK;

int8_t board[8][8];

bool gameOver = false;
bool cpuThinking = false;

// =====================================================
// COM mode / ESP-NOW
// =====================================================

constexpr uint8_t COM_WIFI_CHANNEL = 1;

// Waiting time for the first MORI-I.
constexpr uint32_t COM_WAIT_TIMEOUT_MS = 3000;

// Waiting time for ACCEPT on the second MORI-I.
constexpr uint32_t COM_CONNECT_TIMEOUT_MS = 3000;

// HELLO / JOIN transmission interval.
constexpr uint32_t COM_PACKET_INTERVAL_MS = 250;

// CONNECTED display time.
constexpr uint32_t COM_RESULT_DISPLAY_MS = 1200;

// A received HELLO is considered valid for this period.
constexpr uint32_t COM_OFFER_VALID_MS = 1000;

constexpr uint32_t COM_PACKET_MAGIC = 0x4D4F5249;  // "MORI"

enum ComPacketType : uint8_t {
  COM_PACKET_HELLO = 1,
  COM_PACKET_JOIN = 2,
  COM_PACKET_ACCEPT = 3,
  COM_PACKET_MOVE = 4,
  COM_PACKET_PASS = 5,
  COM_PACKET_GAME_END = 6
};


struct __attribute__((packed)) ComPacket {
  uint32_t magic;
  uint8_t type;

  // MOVE packet data
  uint8_t moveNo;
  int8_t row;
  int8_t col;
};
enum ComState : uint8_t {
  COM_IDLE,
  COM_WAITING,
  COM_CONNECTING,
  COM_CONNECTED,
  COM_NOT_FOUND,
  COM_LINKED
};

ComState comState = COM_IDLE;

bool espNowReady = false;

// True after the COM link has been established.
bool comLinked = false;

// Local stone color in COM mode.
int8_t comLocalPlayer = EMPTY;

// Packet information transferred from callback to loop().
volatile bool comHelloReceived = false;
volatile bool comJoinReceived = false;
volatile bool comAcceptReceived = false;

uint8_t receivedHelloMac[6] = { 0 };
uint8_t receivedJoinMac[6] = { 0 };
uint8_t receivedAcceptMac[6] = { 0 };

// HELLO may arrive before the second unit presses COM.
bool comOfferAvailable = false;
uint8_t comOfferMac[6] = { 0 };
uint32_t comOfferReceivedTime = 0;

// MAC address of the linked unit.
uint8_t comPeerMac[6] = { 0 };

uint32_t comStateStart = 0;
uint32_t comLastSendTime = 0;

const uint8_t COM_BROADCAST_MAC[6] = {
  0xFF, 0xFF, 0xFF,
  0xFF, 0xFF, 0xFF
};

// MOVE information transferred from callback to loop().
volatile bool comMoveReceived = false;

uint8_t receivedMoveMac[6] = { 0 };

volatile uint8_t receivedMoveNo = 0;
volatile int8_t receivedMoveRow = -1;
volatile int8_t receivedMoveCol = -1;

// Number of stones actually placed after the initial four stones.
uint8_t comMoveNo = 0;

// =====================================================
// COM game control
// =====================================================

// True while the local AI is calculating.
bool comMoveInProgress = false;

// True after the COM game has ended.
bool comGameFinished = false;

// Number of consecutive passes.
// Normally this becomes 0 or 1.
// Two consecutive no-move states mean game over.
uint8_t comConsecutivePasses = 0;

// Received COM events
volatile bool comPassReceived = false;
volatile bool comGameEndReceived = false;

uint8_t receivedPassMac[6] = { 0 };
uint8_t receivedGameEndMac[6] = { 0 };

volatile uint8_t receivedPassMoveNo = 0;
volatile uint8_t receivedGameEndMoveNo = 0;


// Default AI level
int aiLevel = 2;

constexpr int MAX_AI_LEVEL = 3;

// Search depth for each level
const int AI_DEPTHS[4] = {
  2,  // LEVEL 1
  4,  // LEVEL 2
  5,   // LEVEL 3
  6    // LEVEL 4
};

uint32_t searchNodes = 0;
uint32_t lastThinkTime = 0;

// =====================================================
// Eight search directions
// =====================================================

const int8_t DIR_X[8] = {
  -1, 0, 1,
  -1, 1,
  -1, 0, 1
};

const int8_t DIR_Y[8] = {
  -1, -1, -1,
  0, 0,
  1, 1, 1
};

// =====================================================
// Positional evaluation table
//
// Corners are very valuable.
// Squares next to an empty corner are dangerous.
// =====================================================

const int16_t POSITION_WEIGHT[8][8] = {
  { 120, -30, 20, 5, 5, 20, -30, 120 },
  { -30, -50, -5, -5, -5, -5, -50, -30 },
  { 20, -5, 15, 3, 3, 15, -5, 20 },
  { 5, -5, 3, 3, 3, 3, -5, 5 },
  { 5, -5, 3, 3, 3, 3, -5, 5 },
  { 20, -5, 15, 3, 3, 15, -5, 20 },
  { -30, -50, -5, -5, -5, -5, -50, -30 },
  { 120, -30, 20, 5, 5, 20, -30, 120 }
};

// =====================================================
// Utility functions
// =====================================================

bool pointInRect(int x, int y, const Rect &rect) {
  return (
    x >= rect.x && x < rect.x + rect.w && y >= rect.y && y < rect.y + rect.h);
}

bool insideBoard(int row, int col) {
  return (
    row >= 0 && row < 8 && col >= 0 && col < 8);
}

void copyBoard(
  const int8_t source[8][8],
  int8_t destination[8][8]) {
  memcpy(destination, source, sizeof(board));
}

const char *colorName(int8_t player) {
  return (player == BLACK) ? "BLACK" : "WHITE";
}

// =====================================================
// Touch calibration
// =====================================================

void drawCalibrationTarget(
  int x,
  int y,
  const char *message) {
  tft.fillScreen(ILI9341_BLACK);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(35, 105);
  tft.print(message);

  tft.drawCircle(x, y, 10, ILI9341_YELLOW);
  tft.drawCircle(x, y, 4, ILI9341_RED);

  tft.drawLine(
    x - 14,
    y,
    x + 14,
    y,
    ILI9341_YELLOW);

  tft.drawLine(
    x,
    y - 14,
    x,
    y + 14,
    ILI9341_YELLOW);
}

bool startupForceCalibrationRequested() {
  // Allow the touch controller and IRQ signal to settle.
  delay(100);

  // A force-calibration request must already be active
  // when this check begins.
  if (!touch.touched()) {
    return false;
  }

  uint32_t holdStart = millis();

  while (millis() - holdStart < FORCE_CAL_HOLD_MS) {
    if (!touch.touched()) {
      return false;
    }

    TS_Point point = touch.getPoint();

    if (point.z < MIN_PRESSURE) {
      return false;
    }

    delay(20);
  }

  Serial.println(
    "Startup touch held for 2 seconds.");

  Serial.println(
    "Forced calibration requested.");

  return true;
}

bool waitForStartupTouchRelease() {
  tft.fillScreen(ILI9341_BLACK);

  tft.setTextColor(ILI9341_YELLOW);
  tft.setTextSize(2);

  tft.setCursor(65, 85);
  tft.print("FORCE CALIBRATION");

  tft.setTextColor(ILI9341_WHITE);

  tft.setCursor(72, 125);
  tft.print("RELEASE TOUCH");

  uint32_t releaseStart = millis();

  while (touch.touched()) {
    if (
      millis() - releaseStart >= FORCE_CAL_RELEASE_TIMEOUT_MS) {
      tft.fillScreen(ILI9341_BLACK);

      tft.setTextColor(ILI9341_RED);
      tft.setTextSize(2);

      tft.setCursor(50, 90);
      tft.print("TOUCH INPUT ERROR");

      tft.setTextColor(ILI9341_WHITE);
      tft.setTextSize(1);

      tft.setCursor(48, 130);
      tft.print("Touch remains active.");

      Serial.println(
        "Touch release timeout.");

      Serial.println(
        "Touch panel or touch input may be faulty.");

      return false;
    }

    delay(10);
  }

  delay(300);

  return true;
}

TS_Point readStableTouch() {
  constexpr int SAMPLE_COUNT = 12;

  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  int sampleCount = 0;

  while (!touch.touched()) {
    delay(5);
  }

  delay(40);

  while (
    touch.touched() && sampleCount < SAMPLE_COUNT) {
    TS_Point point = touch.getPoint();

    if (point.z > MIN_PRESSURE) {
      sumX += point.x;
      sumY += point.y;
      sumZ += point.z;

      sampleCount++;
    }

    delay(8);
  }

  while (touch.touched()) {
    delay(5);
  }

  delay(150);

  if (sampleCount == 0) {
    return TS_Point(0, 0, 0);
  }

  return TS_Point(
    sumX / sampleCount,
    sumY / sampleCount,
    sumZ / sampleCount);
}

void saveCalibration() {
  preferences.begin("MORI_TOUCH", false);

  preferences.putInt("xmin", rawXMin);
  preferences.putInt("xmax", rawXMax);
  preferences.putInt("ymin", rawYMin);
  preferences.putInt("ymax", rawYMax);
  preferences.putBool("valid", true);

  preferences.end();

  Serial.println("Calibration data saved.");
}

bool loadCalibration() {
  preferences.begin("MORI_TOUCH", true);

  bool valid = preferences.getBool("valid", false);

  if (valid) {
    rawXMin = preferences.getInt("xmin", 0);
    rawXMax = preferences.getInt("xmax", 0);
    rawYMin = preferences.getInt("ymin", 0);
    rawYMax = preferences.getInt("ymax", 0);
  }

  preferences.end();

  if (!valid) {
    return false;
  }

  if (
    rawXMin == rawXMax || rawYMin == rawYMax) {
    return false;
  }

  Serial.println("Calibration data loaded.");

  Serial.printf(
    "X range: %d to %d\n",
    rawXMin,
    rawXMax);

  Serial.printf(
    "Y range: %d to %d\n",
    rawYMin,
    rawYMax);

  return true;
}

void calibrateTouch() {
  TS_Point topLeft;
  TS_Point topRight;
  TS_Point bottomRight;
  TS_Point bottomLeft;

  drawCalibrationTarget(
    CAL_MARGIN,
    CAL_MARGIN,
    "Touch LEFT TOP");

  topLeft = readStableTouch();

  drawCalibrationTarget(
    tft.width() - CAL_MARGIN,
    CAL_MARGIN,
    "Touch RIGHT TOP");

  topRight = readStableTouch();

  drawCalibrationTarget(
    tft.width() - CAL_MARGIN,
    tft.height() - CAL_MARGIN,
    "Touch RIGHT BOTTOM");

  bottomRight = readStableTouch();

  drawCalibrationTarget(
    CAL_MARGIN,
    tft.height() - CAL_MARGIN,
    "Touch LEFT BOTTOM");

  bottomLeft = readStableTouch();

  rawXMin = (topLeft.x + bottomLeft.x) / 2;

  rawXMax = (topRight.x + bottomRight.x) / 2;

  rawYMin = (topLeft.y + topRight.y) / 2;

  rawYMax = (bottomLeft.y + bottomRight.y) / 2;

  Serial.println();
  Serial.println("=== Calibration Result ===");

  Serial.printf("rawXMin = %d\n", rawXMin);
  Serial.printf("rawXMax = %d\n", rawXMax);
  Serial.printf("rawYMin = %d\n", rawYMin);
  Serial.printf("rawYMax = %d\n", rawYMax);

  saveCalibration();

  calibrated = true;

  tft.fillScreen(ILI9341_BLACK);

  tft.setTextColor(ILI9341_GREEN);
  tft.setTextSize(3);

  tft.setCursor(38, 90);
  tft.print("CALIBRATION");

  tft.setCursor(135, 130);
  tft.print("OK");

  delay(1000);
}

int rawToScreenX(int rawX) {
  long screenX = map(
    rawX,
    rawXMin,
    rawXMax,
    CAL_MARGIN,
    tft.width() - CAL_MARGIN);

  return constrain(
    screenX,
    0,
    tft.width() - 1);
}

int rawToScreenY(int rawY) {
  long screenY = map(
    rawY,
    rawYMin,
    rawYMax,
    CAL_MARGIN,
    tft.height() - CAL_MARGIN);

  return constrain(
    screenY,
    0,
    tft.height() - 1);
}

bool getTouchPosition(int &screenX, int &screenY) {
  if (!touch.tirqTouched()) {
    return false;
  }

  if (!touch.touched()) {
    return false;
  }

  TS_Point point = touch.getPoint();

  if (point.z < MIN_PRESSURE) {
    return false;
  }

  screenX = rawToScreenX(point.x);
  screenY = rawToScreenY(point.y);

  return true;
}

void waitTouchRelease() {
  while (touch.touched()) {
    delay(5);
  }

  delay(80);
}

// =====================================================
// Reversi rule processing
// =====================================================

int countFlipsDirection(
  const int8_t position[8][8],
  int row,
  int col,
  int8_t player,
  int dx,
  int dy) {
  int currentRow = row + dy;
  int currentCol = col + dx;

  int8_t opponent = -player;
  int count = 0;

  while (
    insideBoard(currentRow, currentCol) && position[currentRow][currentCol] == opponent) {
    count++;

    currentRow += dy;
    currentCol += dx;
  }

  if (
    count > 0 && insideBoard(currentRow, currentCol) && position[currentRow][currentCol] == player) {
    return count;
  }

  return 0;
}

bool isLegalMove(
  const int8_t position[8][8],
  int row,
  int col,
  int8_t player) {
  if (!insideBoard(row, col)) {
    return false;
  }

  if (position[row][col] != EMPTY) {
    return false;
  }

  for (int direction = 0; direction < 8; direction++) {
    int flips = countFlipsDirection(
      position,
      row,
      col,
      player,
      DIR_X[direction],
      DIR_Y[direction]);

    if (flips > 0) {
      return true;
    }
  }

  return false;
}

int applyMove(
  int8_t position[8][8],
  int row,
  int col,
  int8_t player) {
  if (!isLegalMove(position, row, col, player)) {
    return 0;
  }

  position[row][col] = player;

  int totalFlipped = 0;

  for (int direction = 0; direction < 8; direction++) {
    int dx = DIR_X[direction];
    int dy = DIR_Y[direction];

    int flips = countFlipsDirection(
      position,
      row,
      col,
      player,
      dx,
      dy);

    for (int step = 1; step <= flips; step++) {
      position[row + dy * step][col + dx * step] = player;
    }

    totalFlipped += flips;
  }

  return totalFlipped;
}

bool hasLegalMove(
  const int8_t position[8][8],
  int8_t player) {
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (isLegalMove(position, row, col, player)) {
        return true;
      }
    }
  }

  return false;
}

int countLegalMoves(
  const int8_t position[8][8],
  int8_t player) {
  int count = 0;

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (isLegalMove(position, row, col, player)) {
        count++;
      }
    }
  }

  return count;
}

int countPieces(
  const int8_t position[8][8],
  int8_t player) {
  int count = 0;

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (position[row][col] == player) {
        count++;
      }
    }
  }

  return count;
}

bool isTerminalPosition(
  const int8_t position[8][8]) {
  return (
    !hasLegalMove(position, BLACK) && !hasLegalMove(position, WHITE));
}

// =====================================================
// Board evaluation
//
// Positive score means the position is good for CPU.
// Negative score means the position is good for human.
// =====================================================

int evaluateBoard(
  const int8_t position[8][8]) {
  int score = 0;

  int cpuPieces = 0;
  int humanPieces = 0;

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (position[row][col] == cpuPlayer) {
        score += POSITION_WEIGHT[row][col];
        cpuPieces++;
      } else if (position[row][col] == humanPlayer) {
        score -= POSITION_WEIGHT[row][col];
        humanPieces++;
      }
    }
  }

  int cpuMobility =
    countLegalMoves(position, cpuPlayer);

  int humanMobility =
    countLegalMoves(position, humanPlayer);

  // Preserve CPU choices while reducing human choices.
  score += (cpuMobility - humanMobility) * 8;

  int emptySquares =
    64 - cpuPieces - humanPieces;

  // Piece count becomes more important near the end.
  if (emptySquares <= 14) {
    score += (cpuPieces - humanPieces) * 12;
  } else {
    score += (cpuPieces - humanPieces);
  }

  return score;
}

// =====================================================
// Minimax with alpha-beta pruning
// =====================================================

int minimax(
  const int8_t position[8][8],
  int depth,
  int8_t player,
  int alpha,
  int beta) {
  searchNodes++;

  bool terminal = isTerminalPosition(position);

  if (terminal) {
    int cpuPieces =
      countPieces(position, cpuPlayer);

    int humanPieces =
      countPieces(position, humanPlayer);

    if (cpuPieces > humanPieces) {
      return 100000 + (cpuPieces - humanPieces);
    }

    if (humanPieces > cpuPieces) {
      return -100000 - (humanPieces - cpuPieces);
    }

    return 0;
  }

  if (depth <= 0) {
    return evaluateBoard(position);
  }

  // Pass
  if (!hasLegalMove(position, player)) {
    return minimax(
      position,
      depth - 1,
      -player,
      alpha,
      beta);
  }

  // CPU maximizes the score.
  if (player == cpuPlayer) {
    int bestScore = -1000000;

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        if (!isLegalMove(position, row, col, player)) {
          continue;
        }

        int8_t nextBoard[8][8];
        copyBoard(position, nextBoard);

        applyMove(
          nextBoard,
          row,
          col,
          player);

        int score = minimax(
          nextBoard,
          depth - 1,
          -player,
          alpha,
          beta);

        if (score > bestScore) {
          bestScore = score;
        }

        if (score > alpha) {
          alpha = score;
        }

        if (beta <= alpha) {
          return bestScore;
        }
      }
    }

    return bestScore;
  }

  // Human minimizes the CPU score.
  int bestScore = 1000000;

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (!isLegalMove(position, row, col, player)) {
        continue;
      }

      int8_t nextBoard[8][8];
      copyBoard(position, nextBoard);

      applyMove(
        nextBoard,
        row,
        col,
        player);

      int score = minimax(
        nextBoard,
        depth - 1,
        -player,
        alpha,
        beta);

      if (score < bestScore) {
        bestScore = score;
      }

      if (score < beta) {
        beta = score;
      }

      if (beta <= alpha) {
        return bestScore;
      }
    }
  }

  return bestScore;
}

struct MoveCandidate {
  int8_t row;
  int8_t col;
};

bool findBestMove(
  const int8_t position[8][8],
  int depth,
  int &bestRow,
  int &bestCol,
  int &bestScore)
{
  MoveCandidate bestMoves[64];
  int bestMoveCount = 0;

  bool found = false;

  bestRow = -1;
  bestCol = -1;
  bestScore = -1000000;

  // -------------------------------------------------
  // Evaluate one legal move and keep every move
  // having the current best score.
  // -------------------------------------------------

  auto evaluateMove =
    [&](int row, int col) {

      if (!isLegalMove(
            position,
            row,
            col,
            cpuPlayer)) {
        return;
      }

      int8_t nextBoard[8][8];
      copyBoard(position, nextBoard);

      applyMove(
        nextBoard,
        row,
        col,
        cpuPlayer);

      int score = minimax(
        nextBoard,
        depth - 1,
        humanPlayer,
        -1000000,
        1000000);

      // A better score was found.
      // Discard all previous candidates.
      if (!found || score > bestScore) {
        found = true;

        bestScore = score;

        bestMoveCount = 1;
        bestMoves[0].row = row;
        bestMoves[0].col = col;

        return;
      }

      // Same best score:
      // keep this move as another best candidate.
      if (
        score == bestScore &&
        bestMoveCount < 64
      ) {
        bestMoves[bestMoveCount].row = row;
        bestMoves[bestMoveCount].col = col;

        bestMoveCount++;
      }
    };

  // -------------------------------------------------
  // Search corners first to preserve the existing
  // search order.
  // -------------------------------------------------

  const int preferredMoves[4][2] = {
    { 0, 0 },
    { 0, 7 },
    { 7, 0 },
    { 7, 7 }
  };

  for (int index = 0; index < 4; index++) {
    evaluateMove(
      preferredMoves[index][0],
      preferredMoves[index][1]);
  }

  // -------------------------------------------------
  // Search all non-corner moves.
  // -------------------------------------------------

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      bool corner =
        (row == 0 || row == 7) &&
        (col == 0 || col == 7);

      if (corner) {
        continue;
      }

      evaluateMove(row, col);
    }
  }

  if (!found || bestMoveCount <= 0) {
    return false;
  }

  // -------------------------------------------------
  // Select one move randomly only when multiple
  // moves share exactly the same best score.
  // -------------------------------------------------

  int selectedIndex = 0;

  if (bestMoveCount > 1) {
    selectedIndex =
      random(bestMoveCount);
  }

  bestRow = bestMoves[selectedIndex].row;
  bestCol = bestMoves[selectedIndex].col;

  Serial.printf(
    "Best move candidates : %d\n",
    bestMoveCount);

  Serial.printf(
    "Selected candidate   : %d\n",
    selectedIndex + 1);

  return true;
}


// =====================================================
// ESP-NOW communication
// =====================================================

void printMacAddress(const uint8_t *mac) {
  Serial.printf(
    "%02X:%02X:%02X:%02X:%02X:%02X",
    mac[0],
    mac[1],
    mac[2],
    mac[3],
    mac[4],
    mac[5]);
}


bool registerComPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) {
    return true;
  }

  esp_now_peer_info_t peer = {};

  memcpy(
    peer.peer_addr,
    mac,
    6);

  peer.channel = COM_WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  esp_err_t result =
    esp_now_add_peer(&peer);

  if (result != ESP_OK) {
    Serial.printf(
      "COM peer registration failed: %d\n",
      static_cast<int>(result));

    return false;
  }

  return true;
}


bool sendComPacket(
  const uint8_t *destination,
  uint8_t packetType) {
  if (!espNowReady) {
    return false;
  }

  if (!registerComPeer(destination)) {
    return false;
  }

  ComPacket packet = {};

  packet.magic = COM_PACKET_MAGIC;
  packet.type = packetType;

  packet.moveNo = 0;
  packet.row = -1;
  packet.col = -1;

  esp_err_t result = esp_now_send(
    destination,
    reinterpret_cast<const uint8_t *>(&packet),
    sizeof(packet));

  return result == ESP_OK;
}

bool sendComMovePacket(
  uint8_t moveNo,
  int row,
  int col) {
  if (!espNowReady || !comLinked) {
    return false;
  }

  if (!registerComPeer(comPeerMac)) {
    return false;
  }

  ComPacket packet = {};

  packet.magic = COM_PACKET_MAGIC;
  packet.type = COM_PACKET_MOVE;

  packet.moveNo = moveNo;
  packet.row = static_cast<int8_t>(row);
  packet.col = static_cast<int8_t>(col);

  esp_err_t result = esp_now_send(
    comPeerMac,
    reinterpret_cast<const uint8_t *>(&packet),
    sizeof(packet));

  if (result != ESP_OK) {
    Serial.printf(
      "COM MOVE send failed: %d\n",
      static_cast<int>(result));

    return false;
  }

  Serial.printf(
    "COM MOVE sent: moveNo=%u row=%d col=%d\n",
    moveNo,
    row,
    col);

  return true;
}

bool sendComControlPacket(
  uint8_t packetType,
  uint8_t moveNo) {
  if (!espNowReady || !comLinked) {
    return false;
  }

  if (!registerComPeer(comPeerMac)) {
    return false;
  }

  ComPacket packet = {};

  packet.magic = COM_PACKET_MAGIC;
  packet.type = packetType;
  packet.moveNo = moveNo;
  packet.row = -1;
  packet.col = -1;

  esp_err_t result = esp_now_send(
    comPeerMac,
    reinterpret_cast<const uint8_t *>(&packet),
    sizeof(packet));

  if (result != ESP_OK) {
    Serial.printf(
      "COM control packet send failed: type=%u error=%d\n",
      packetType,
      static_cast<int>(result));

    return false;
  }

  return true;
}


bool sendComPassPacket() {
  bool sent = sendComControlPacket(
    COM_PACKET_PASS,
    comMoveNo);

  if (sent) {
    Serial.printf(
      "COM PASS sent: moveNo=%u player=%s\n",
      comMoveNo,
      colorName(comLocalPlayer));
  }

  return sent;
}


bool sendComGameEndPacket() {
  bool sent = sendComControlPacket(
    COM_PACKET_GAME_END,
    comMoveNo);

  if (sent) {
    Serial.printf(
      "COM GAME_END sent: moveNo=%u\n",
      comMoveNo);
  }

  return sent;
}



void onEspNowReceive(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int length) {
  if (length != sizeof(ComPacket)) {
    return;
  }

  ComPacket packet;
  memcpy(&packet, data, sizeof(packet));

  if (packet.magic != COM_PACKET_MAGIC) {
    return;
  }

  switch (packet.type) {
    case COM_PACKET_HELLO:
      memcpy(
        receivedHelloMac,
        info->src_addr,
        6);

      comHelloReceived = true;
      break;

    case COM_PACKET_JOIN:
      memcpy(
        receivedJoinMac,
        info->src_addr,
        6);

      comJoinReceived = true;
      break;

    case COM_PACKET_ACCEPT:
      memcpy(
        receivedAcceptMac,
        info->src_addr,
        6);

      comAcceptReceived = true;
      break;

    case COM_PACKET_MOVE:
      memcpy(
        receivedMoveMac,
        info->src_addr,
        6);

      receivedMoveNo = packet.moveNo;
      receivedMoveRow = packet.row;
      receivedMoveCol = packet.col;

      comMoveReceived = true;
      break;

    case COM_PACKET_PASS:
      memcpy(
        receivedPassMac,
        info->src_addr,
        6);

      receivedPassMoveNo = packet.moveNo;
      comPassReceived = true;
      break;

    case COM_PACKET_GAME_END:
      memcpy(
        receivedGameEndMac,
        info->src_addr,
        6);

      receivedGameEndMoveNo = packet.moveNo;
      comGameEndReceived = true;
      break;

    default:
      break;
  }
}


bool initializeEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_err_t channelResult = esp_wifi_set_channel(
    COM_WIFI_CHANNEL,
    WIFI_SECOND_CHAN_NONE);

  if (channelResult != ESP_OK) {
    Serial.printf(
      "Wi-Fi channel setting failed: %d\n",
      static_cast<int>(channelResult));

    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println(
      "ESP-NOW initialization failed.");

    return false;
  }

  esp_now_register_recv_cb(onEspNowReceive);

  if (!registerComPeer(COM_BROADCAST_MAC)) {
    esp_now_deinit();
    return false;
  }

  Serial.println();
  Serial.println("=== ESP-NOW READY ===");

  Serial.printf(
    "Wi-Fi channel: %u\n",
    COM_WIFI_CHANNEL);

  Serial.print("Local MAC: ");
  Serial.println(WiFi.macAddress());

  return true;
}


void clearComReceiveFlags() {
  comHelloReceived = false;
  comJoinReceived = false;
  comAcceptReceived = false;
  comMoveReceived = false;
  comPassReceived = false;
  comGameEndReceived = false;

  memset(
    receivedHelloMac,
    0,
    sizeof(receivedHelloMac));

  memset(
    receivedJoinMac,
    0,
    sizeof(receivedJoinMac));

  memset(
    receivedAcceptMac,
    0,
    sizeof(receivedAcceptMac));

  memset(
    receivedMoveMac,
    0,
    sizeof(receivedMoveMac));

  memset(
    receivedPassMac,
    0,
    sizeof(receivedPassMac));

  memset(
    receivedGameEndMac,
    0,
    sizeof(receivedGameEndMac));

  receivedMoveNo = 0;
  receivedMoveRow = -1;
  receivedMoveCol = -1;

  receivedPassMoveNo = 0;
  receivedGameEndMoveNo = 0;
}

void startComMode() {
  if (!espNowReady) {
    Serial.println();
    Serial.println("COM mode unavailable.");
    Serial.println("ESP-NOW is not ready.");

    comState = COM_NOT_FOUND;
    comStateStart = millis();

    drawPanel();
    return;
  }

  comLinked = false;
  comLocalPlayer = EMPTY;

  clearComReceiveFlags();

  uint32_t now = millis();

  bool recentOffer =
    comOfferAvailable && now - comOfferReceivedTime <= COM_OFFER_VALID_MS;

  if (recentOffer) {
    // This unit pressed COM after receiving HELLO.
    // Therefore this unit becomes WHITE.
    memcpy(
      comPeerMac,
      comOfferMac,
      6);

    comState = COM_CONNECTING;
    comStateStart = now;

    comLastSendTime =
      now - COM_PACKET_INTERVAL_MS;

    Serial.println();
    Serial.println("=== COM CONNECTING ===");

    Serial.print("Waiting unit MAC: ");
    printMacAddress(comPeerMac);
    Serial.println();

    drawPanel();
    return;
  }

  // No waiting unit was detected.
  // This unit becomes the first waiting candidate.
  memset(
    comPeerMac,
    0,
    sizeof(comPeerMac));

  comState = COM_WAITING;
  comStateStart = now;

  comLastSendTime =
    now - COM_PACKET_INTERVAL_MS;

  Serial.println();
  Serial.println("=== COM WAITING ===");

  drawPanel();
}

void finishComGame(
  bool receivedFromPeer) {
  if (comGameFinished) {
    return;
  }

  comGameFinished = true;
  comMoveInProgress = false;
  gameOver = true;

  int blackCount =
    countPieces(board, BLACK);

  int whiteCount =
    countPieces(board, WHITE);

  Serial.println();
  Serial.println("=== COM GAME OVER ===");

  Serial.printf(
    "Final move number: %u\n",
    comMoveNo);

  Serial.printf(
    "BLACK: %d\n",
    blackCount);

  Serial.printf(
    "WHITE: %d\n",
    whiteCount);

  Serial.printf(
    "Ended by: %s\n",
    receivedFromPeer
      ? "peer GAME_END"
      : "local legal-move check");

  drawFullScreen();

  char scoreText[32];

  snprintf(
    scoreText,
    sizeof(scoreText),
    "BLACK %d WHITE %d",
    blackCount,
    whiteCount);

  if (blackCount > whiteCount) {
    showTemporaryMessage(
      "BLACK WINS",
      scoreText,
      ILI9341_GREEN,
      3000);
  } else if (whiteCount > blackCount) {
    showTemporaryMessage(
      "WHITE WINS",
      scoreText,
      ILI9341_GREEN,
      3000);
  } else {
    showTemporaryMessage(
      "DRAW GAME",
      scoreText,
      ILI9341_YELLOW,
      3000);
  }
  // -------------------------------------------------
  // Close only the COM game session.
  //
  // Keep ESP-NOW active so that another COM opponent
  // can be discovered later.
  //
  // The final board position is intentionally kept.
  // -------------------------------------------------

  comLinked = false;
  comLocalPlayer = EMPTY;
  comMoveInProgress = false;
  comConsecutivePasses = 0;

  clearComReceiveFlags();

  memset(
    comPeerMac,
    0,
    sizeof(comPeerMac)
  );

  comOfferAvailable = false;

  comState = COM_IDLE;

  Serial.println();
  Serial.println(
    "COM game session closed."
  );

  Serial.println(
    "Normal panel operation restored."
  );

  drawFullScreen();
}


void establishComLink(int8_t localPlayer) {
  comLocalPlayer = localPlayer;
  comLinked = true;

  // Use the existing player variables for panel display.
  humanPlayer = localPlayer;
  cpuPlayer = -localPlayer;

  // Synchronize both boards to the initial position.
  memset(board, 0, sizeof(board));

  board[3][3] = WHITE;
  board[3][4] = BLACK;
  board[4][3] = BLACK;
  board[4][4] = WHITE;

  currentPlayer = BLACK;

  gameOver = false;
  cpuThinking = false;

  searchNodes = 0;
  lastThinkTime = 0;

  comMoveNo = 0;
  comMoveInProgress = false;
  comGameFinished = false;
  comConsecutivePasses = 0;

  comMoveReceived = false;
  comPassReceived = false;
  comGameEndReceived = false;

  receivedMoveNo = 0;
  receivedMoveRow = -1;
  receivedMoveCol = -1;

  receivedPassMoveNo = 0;
  receivedGameEndMoveNo = 0;


  comState = COM_CONNECTED;
  comStateStart = millis();

  Serial.println();
  Serial.println("=== COM LINK CONNECTED ===");

  Serial.printf(
    "Local player: %s\n",
    colorName(comLocalPlayer));

  Serial.print("Peer MAC: ");
  printMacAddress(comPeerMac);
  Serial.println();

  drawFullScreen();
}


void finishComSearchNotFound() {
  comState = COM_NOT_FOUND;
  comStateStart = millis();

  comLinked = false;
  comLocalPlayer = EMPTY;

  Serial.println();
  Serial.println("=== COM PEER NOT FOUND ===");

  drawPanel();
}


void processComMode() {
  uint32_t now = millis();

  // -------------------------------------------------
  // Store HELLO packets even before COM is pressed.
  // This lets the second unit identify the waiting unit.
  // -------------------------------------------------

  if (comHelloReceived) {
    comHelloReceived = false;

    memcpy(
      comOfferMac,
      receivedHelloMac,
      6);

    comOfferReceivedTime = now;
    comOfferAvailable = true;

    if (comState == COM_IDLE) {
      Serial.print(
        "COM waiting unit detected: ");

      printMacAddress(comOfferMac);
      Serial.println();
    }
  }

  if (
    comOfferAvailable && now - comOfferReceivedTime > COM_OFFER_VALID_MS) {
    comOfferAvailable = false;
  }

  // -------------------------------------------------
  // First unit: WAITING
  // -------------------------------------------------

  if (comState == COM_WAITING) {
    if (comJoinReceived) {
      comJoinReceived = false;

      memcpy(
        comPeerMac,
        receivedJoinMac,
        6);

      Serial.println();
      Serial.println("COM JOIN received.");

      Serial.print("Joining unit MAC: ");
      printMacAddress(comPeerMac);
      Serial.println();

      bool accepted = sendComPacket(
        comPeerMac,
        COM_PACKET_ACCEPT);

      if (accepted) {
        Serial.println(
          "COM ACCEPT sent.");

        // First unit becomes BLACK.
        establishComLink(BLACK);
      } else {
        Serial.println(
          "COM ACCEPT send failed.");
      }

      return;
    }

    if (
      now - comLastSendTime >= COM_PACKET_INTERVAL_MS) {
      comLastSendTime = now;

      bool sent = sendComPacket(
        COM_BROADCAST_MAC,
        COM_PACKET_HELLO);

      if (sent) {
        Serial.println(
          "ESP-NOW HELLO sent.");
      } else {
        Serial.println(
          "ESP-NOW HELLO send failed.");
      }
    }

    if (
      now - comStateStart >= COM_WAIT_TIMEOUT_MS) {
      finishComSearchNotFound();
    }

    return;
  }

  // -------------------------------------------------
  // Second unit: CONNECTING
  // -------------------------------------------------

  if (comState == COM_CONNECTING) {
    if (comAcceptReceived) {
      comAcceptReceived = false;

      // Accept only from the waiting unit selected earlier.
      if (
        memcmp(
          receivedAcceptMac,
          comPeerMac,
          6)
        == 0) {
        Serial.println();
        Serial.println("COM ACCEPT received.");

        // Second unit becomes WHITE.
        establishComLink(WHITE);
        return;
      }
    }

    if (
      now - comLastSendTime >= COM_PACKET_INTERVAL_MS) {
      comLastSendTime = now;

      bool sent = sendComPacket(
        comPeerMac,
        COM_PACKET_JOIN);

      if (sent) {
        Serial.println(
          "ESP-NOW JOIN sent.");
      } else {
        Serial.println(
          "ESP-NOW JOIN send failed.");
      }
    }

    if (
      now - comStateStart >= COM_CONNECT_TIMEOUT_MS) {
      finishComSearchNotFound();
    }

    return;
  }

  // -------------------------------------------------
  // CONNECTED message
  // -------------------------------------------------

  if (comState == COM_CONNECTED) {
    if (
      now - comStateStart >= COM_RESULT_DISPLAY_MS) {
      comState = COM_LINKED;

      Serial.println(
        "COM link ready. First MOVE test will start.");

      drawFullScreen();
    }

    return;
  }

  // -------------------------------------------------
  // NOT FOUND message
  // -------------------------------------------------

  if (comState == COM_NOT_FOUND) {
    if (
      now - comStateStart >= COM_RESULT_DISPLAY_MS) {
      comState = COM_IDLE;

      Serial.println(
        "COM mode returned to normal game.");

      drawFullScreen();
    }

    return;
  }
}




// =====================================================
// Drawing functions
// =====================================================

void drawButton(
  const Rect &rect,
  const char *label,
  uint16_t color) {
  tft.fillRoundRect(
    rect.x,
    rect.y,
    rect.w,
    rect.h,
    4,
    color);

  tft.drawRoundRect(
    rect.x,
    rect.y,
    rect.w,
    rect.h,
    4,
    ILI9341_WHITE);

  tft.setTextSize(1);
  tft.setTextColor(ILI9341_BLACK);

  int labelWidth = strlen(label) * 6;

  int textX =
    rect.x + (rect.w - labelWidth) / 2;

  int textY =
    rect.y + (rect.h - 8) / 2;

  tft.setCursor(textX, textY);
  tft.print(label);
}

void drawBoardGrid() {
  tft.fillRect(
    BOARD_X,
    BOARD_Y,
    BOARD_SIZE,
    BOARD_SIZE,
    ILI9341_DARKGREEN);

  for (int index = 0; index <= 8; index++) {
    int x =
      BOARD_X + index * CELL_SIZE;

    int y =
      BOARD_Y + index * CELL_SIZE;

    tft.drawLine(
      x,
      BOARD_Y,
      x,
      BOARD_Y + BOARD_SIZE,
      ILI9341_BLACK);

    tft.drawLine(
      BOARD_X,
      y,
      BOARD_X + BOARD_SIZE,
      y,
      ILI9341_BLACK);
  }
}

void drawPiece(
  int row,
  int col,
  int8_t player) {
  int centerX =
    BOARD_X + col * CELL_SIZE + CELL_SIZE / 2;

  int centerY =
    BOARD_Y + row * CELL_SIZE + CELL_SIZE / 2;

  if (player == BLACK) {
    tft.fillCircle(
      centerX,
      centerY,
      11,
      ILI9341_BLACK);

    tft.drawCircle(
      centerX,
      centerY,
      11,
      ILI9341_DARKGREY);
  } else if (player == WHITE) {
    tft.fillCircle(
      centerX,
      centerY,
      11,
      ILI9341_WHITE);

    tft.drawCircle(
      centerX,
      centerY,
      11,
      ILI9341_LIGHTGREY);
  }
}

void drawLegalMark(
  int row,
  int col) {
  int centerX =
    BOARD_X + col * CELL_SIZE + CELL_SIZE / 2;

  int centerY =
    BOARD_Y + row * CELL_SIZE + CELL_SIZE / 2;

  tft.fillCircle(
    centerX,
    centerY,
    3,
    ILI9341_YELLOW);
}

void drawBoard() {
  drawBoardGrid();

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (board[row][col] != EMPTY) {
        drawPiece(
          row,
          col,
          board[row][col]);
      } else if (
        !gameOver && currentPlayer == humanPlayer && isLegalMove(board, row, col, humanPlayer)) {
        drawLegalMark(row, col);
      }
    }
  }
}

void drawPanel() {
  tft.fillRect(
    PANEL_X,
    0,
    SCREEN_WIDTH - PANEL_X,
    SCREEN_HEIGHT,
    ILI9341_NAVY);

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_CYAN);
  tft.setCursor(238, 4);
  tft.print("MORI");

  int blackCount =
    countPieces(board, BLACK);

  int whiteCount =
    countPieces(board, WHITE);

  tft.setTextSize(1);
  tft.setTextColor(ILI9341_WHITE);

  tft.setCursor(238, 28);
  tft.printf("YOU:%s", colorName(humanPlayer));

  tft.setCursor(238, 42);
  tft.printf("B:%d  W:%d", blackCount, whiteCount);

  tft.setCursor(238, 56);
  tft.printf("LEVEL:%d", aiLevel);

  tft.setCursor(238, 72);



  if (comState == COM_WAITING) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("WAITING...");
  } else if (comState == COM_CONNECTING) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("CONNECTING");
  } else if (comState == COM_CONNECTED) {
    tft.setTextColor(ILI9341_GREEN);
    tft.print("CONNECTED");
  } else if (comState == COM_NOT_FOUND) {
    tft.setTextColor(ILI9341_RED);
    tft.print("NOT FOUND");
  }

  else if (comState == COM_LINKED) {
    if (comGameFinished) {
      tft.setTextColor(ILI9341_YELLOW);
      tft.print("GAME OVER");
    } else if (cpuThinking) {
      tft.setTextColor(ILI9341_YELLOW);
      tft.print("THINKING");
    } else if (currentPlayer == comLocalPlayer) {
      tft.setTextColor(ILI9341_GREEN);

      if (comLocalPlayer == BLACK) {
        tft.print("BLACK TURN");
      } else {
        tft.print("WHITE TURN");
      }
    } else {
      tft.setTextColor(ILI9341_CYAN);
      tft.print("OPPONENT");
    }
  }

  else if (gameOver) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("GAME OVER");
  } else if (cpuThinking) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("THINKING");
  } else if (currentPlayer == humanPlayer) {
    tft.setTextColor(ILI9341_GREEN);
    tft.print("YOUR TURN");
  } else {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("CPU TURN");
  }

  char buttonText[16];

  drawButton(
    BUTTON_NEW,
    "NEW GAME",
    ILI9341_GREEN);

  snprintf(
    buttonText,
    sizeof(buttonText),
    "LEVEL %d",
    aiLevel);

  drawButton(
    BUTTON_LEVEL,
    buttonText,
    ILI9341_ORANGE);

  snprintf(
    buttonText,
    sizeof(buttonText),
    "YOU %s",
    colorName(humanPlayer));

  drawButton(
    BUTTON_COLOR,
    buttonText,
    ILI9341_YELLOW);

  drawButton(
    BUTTON_COM,
    "COM",
    ILI9341_CYAN);
}

void drawFullScreen() {
  tft.fillScreen(ILI9341_BLACK);

  drawBoard();
  drawPanel();
}

void showTemporaryMessage(
  const char *line1,
  const char *line2,
  uint16_t color,
  uint32_t duration) {
  tft.fillRoundRect(
    35,
    80,
    250,
    80,
    8,
    ILI9341_BLACK);

  tft.drawRoundRect(
    35,
    80,
    250,
    80,
    8,
    color);

  tft.setTextSize(2);
  tft.setTextColor(color);

  tft.setCursor(55, 96);
  tft.print(line1);

  if (line2 != nullptr) {
    tft.setCursor(55, 126);
    tft.print(line2);
  }

  delay(duration);

  drawFullScreen();
}

// =====================================================
// Game control
// =====================================================

void initializeGame() {
  memset(board, 0, sizeof(board));

  board[3][3] = WHITE;
  board[3][4] = BLACK;
  board[4][3] = BLACK;
  board[4][4] = WHITE;

  // BLACK always starts.
  currentPlayer = BLACK;

  gameOver = false;
  cpuThinking = false;

  searchNodes = 0;
  lastThinkTime = 0;

  Serial.println();
  Serial.println("=== NEW GAME ===");

  Serial.printf(
    "Human: %s\n",
    colorName(humanPlayer));

  Serial.printf(
    "CPU  : %s\n",
    colorName(cpuPlayer));

  Serial.printf(
    "Level: %d\n",
    aiLevel);

  drawFullScreen();
}

void finishGame() {
  gameOver = true;

  drawFullScreen();

  int blackCount =
    countPieces(board, BLACK);

  int whiteCount =
    countPieces(board, WHITE);

  int humanCount =
    countPieces(board, humanPlayer);

  int cpuCount =
    countPieces(board, cpuPlayer);

  char scoreText[32];

  snprintf(
    scoreText,
    sizeof(scoreText),
    "YOU %d  MORI %d",
    humanCount,
    cpuCount);

  Serial.println();
  Serial.println("=== GAME OVER ===");

  Serial.printf(
    "BLACK: %d\n",
    blackCount);

  Serial.printf(
    "WHITE: %d\n",
    whiteCount);

  if (humanCount > cpuCount) {
    showTemporaryMessage(
      "YOU WIN!",
      scoreText,
      ILI9341_GREEN,
      3000);
  } else if (cpuCount > humanCount) {
    showTemporaryMessage(
      "MORI-I WINS",
      scoreText,
      ILI9341_RED,
      3000);
  } else {
    showTemporaryMessage(
      "DRAW GAME",
      scoreText,
      ILI9341_YELLOW,
      3000);
  }
}

void checkNextTurn() {
  bool blackCanMove =
    hasLegalMove(board, BLACK);

  bool whiteCanMove =
    hasLegalMove(board, WHITE);

  if (!blackCanMove && !whiteCanMove) {
    finishGame();
    return;
  }

  if (!hasLegalMove(board, currentPlayer)) {
    if (currentPlayer == humanPlayer) {
      showTemporaryMessage(
        "YOU PASS",
        "CPU TURN",
        ILI9341_YELLOW,
        1200);
    } else {
      showTemporaryMessage(
        "CPU PASS",
        "YOUR TURN",
        ILI9341_YELLOW,
        1200);
    }

    currentPlayer = -currentPlayer;
  }

  drawFullScreen();
}

void performCpuMove() {
  if (
    gameOver || currentPlayer != cpuPlayer) {
    return;
  }

  if (!hasLegalMove(board, cpuPlayer)) {
    currentPlayer = humanPlayer;
    checkNextTurn();
    return;
  }

  cpuThinking = true;
  drawPanel();

  int bestRow;
  int bestCol;
  int bestScore;

  int depth =
    AI_DEPTHS[aiLevel - 1];

  searchNodes = 0;

  uint32_t startTime = millis();

  bool found = findBestMove(
    board,
    depth,
    bestRow,
    bestCol,
    bestScore);

  lastThinkTime =
    millis() - startTime;

  Serial.println();
  Serial.println("=== MORI-I CPU MOVE ===");

  Serial.printf(
    "CPU color    : %s\n",
    colorName(cpuPlayer));

  Serial.printf(
    "Level        : %d\n",
    aiLevel);

  Serial.printf(
    "Depth        : %d\n",
    depth);

  Serial.printf(
    "Move         : row=%d col=%d\n",
    bestRow,
    bestCol);

  Serial.printf(
    "Score        : %d\n",
    bestScore);

  Serial.printf(
    "Nodes        : %lu\n",
    static_cast<unsigned long>(searchNodes));

  Serial.printf(
    "Thinking ms  : %lu\n",
    static_cast<unsigned long>(lastThinkTime));

  if (found) {
    applyMove(
      board,
      bestRow,
      bestCol,
      cpuPlayer);
  }

  cpuThinking = false;
  currentPlayer = humanPlayer;

  drawFullScreen();
  checkNextTurn();
}


void performComLocalTurn() {
  if (
    !comLinked || comState != COM_LINKED || comGameFinished || comMoveInProgress || currentPlayer != comLocalPlayer) {
    return;
  }

  comMoveInProgress = true;

  int8_t opponentPlayer =
    -comLocalPlayer;

  bool localCanMove =
    hasLegalMove(
      board,
      comLocalPlayer);

  bool opponentCanMove =
    hasLegalMove(
      board,
      opponentPlayer);

  // -----------------------------------------------
  // Neither side can move: game over
  // -----------------------------------------------

  if (!localCanMove && !opponentCanMove) {
    Serial.println();
    Serial.println(
      "Neither BLACK nor WHITE has a legal move.");

    sendComGameEndPacket();

    comMoveInProgress = false;

    finishComGame(false);
    return;
  }

  // -----------------------------------------------
  // Local side cannot move: pass
  // -----------------------------------------------

  if (!localCanMove) {
    Serial.println();
    Serial.println("=== COM PASS ===");

    Serial.printf(
      "%s has no legal move.\n",
      colorName(comLocalPlayer));

    bool sent =
      sendComPassPacket();

    if (!sent) {
      Serial.println(
        "COM PASS transmission failed.");
    }

    comConsecutivePasses++;

    currentPlayer =
      opponentPlayer;

    comMoveInProgress = false;

    drawFullScreen();
    return;
  }

  // A legal move exists.
  comConsecutivePasses = 0;

  cpuThinking = true;
  drawPanel();

  Serial.println();
  Serial.println("=== COM LOCAL MOVE ===");

  Serial.printf(
    "Player: %s\n",
    colorName(comLocalPlayer));

  // findBestMove() searches for cpuPlayer.
  // Temporarily assign the local COM color to cpuPlayer.
  int8_t savedHumanPlayer =
    humanPlayer;

  int8_t savedCpuPlayer =
    cpuPlayer;

  humanPlayer =
    opponentPlayer;

  cpuPlayer =
    comLocalPlayer;

  int bestRow = -1;
  int bestCol = -1;
  int bestScore = -1000000;

  int depth =
    AI_DEPTHS[aiLevel - 1];

  searchNodes = 0;

  uint32_t startTime =
    millis();

  bool found = findBestMove(
    board,
    depth,
    bestRow,
    bestCol,
    bestScore);

  lastThinkTime =
    millis() - startTime;

  humanPlayer =
    savedHumanPlayer;

  cpuPlayer =
    savedCpuPlayer;

  cpuThinking = false;

  if (!found) {
    // hasLegalMove() was true, so this should not occur.
    Serial.println(
      "ERROR: legal move exists but AI found none.");

    comMoveInProgress = false;
    drawFullScreen();
    return;
  }

  uint8_t nextMoveNo =
    comMoveNo + 1;

  Serial.printf(
    "Move number : %u\n",
    nextMoveNo);

  Serial.printf(
    "Move : row=%d col=%d\n",
    bestRow,
    bestCol);

  Serial.printf(
    "Score : %d\n",
    bestScore);

  Serial.printf(
    "Nodes : %lu\n",
    static_cast<unsigned long>(searchNodes));

  Serial.printf(
    "Thinking ms : %lu\n",
    static_cast<unsigned long>(lastThinkTime));

  int flipped = applyMove(
    board,
    bestRow,
    bestCol,
    comLocalPlayer);

  if (flipped <= 0) {
    Serial.println(
      "ERROR: selected COM move could not be applied.");

    comMoveInProgress = false;
    drawFullScreen();
    return;
  }

  comMoveNo =
    nextMoveNo;

  currentPlayer =
    opponentPlayer;

  drawFullScreen();

  bool sent = sendComMovePacket(
    comMoveNo,
    bestRow,
    bestCol);

  if (sent) {
    Serial.printf(
      "COM MOVE #%u applied and transmitted.\n",
      comMoveNo);
  } else {
    Serial.printf(
      "COM MOVE #%u applied locally, but transmission failed.\n",
      comMoveNo);
  }

  comMoveInProgress = false;
}

void processReceivedComMove() {
  if (!comMoveReceived) {
    return;
  }

  uint8_t moveNo =
    receivedMoveNo;

  int row =
    receivedMoveRow;

  int col =
    receivedMoveCol;

  uint8_t senderMac[6];

  memcpy(
    senderMac,
    receivedMoveMac,
    6);

  comMoveReceived = false;

  Serial.println();
  Serial.println("=== COM MOVE RECEIVED ===");

  Serial.print("Sender MAC: ");
  printMacAddress(senderMac);
  Serial.println();

  Serial.printf(
    "Move number : %u\n",
    moveNo);

  Serial.printf(
    "Move : row=%d col=%d\n",
    row,
    col);

  if (
    !comLinked || comGameFinished) {
    Serial.println(
      "MOVE ignored: COM game is not active.");

    return;
  }

  if (
    memcmp(
      senderMac,
      comPeerMac,
      6)
    != 0) {
    Serial.println(
      "MOVE ignored: sender MAC does not match peer.");

    return;
  }

  uint8_t expectedMoveNo =
    comMoveNo + 1;

  if (moveNo != expectedMoveNo) {
    Serial.printf(
      "MOVE ignored: expected moveNo=%u\n",
      expectedMoveNo);

    return;
  }

  if (!insideBoard(row, col)) {
    Serial.println(
      "MOVE ignored: position is outside board.");

    return;
  }

  int8_t remotePlayer =
    -comLocalPlayer;

  if (currentPlayer != remotePlayer) {
    Serial.printf(
      "MOVE ignored: expected player=%s\n",
      colorName(currentPlayer));

    return;
  }

  if (!isLegalMove(
        board,
        row,
        col,
        remotePlayer)) {
    Serial.printf(
      "MOVE ignored: position is not legal for %s.\n",
      colorName(remotePlayer));

    return;
  }

  applyMove(
    board,
    row,
    col,
    remotePlayer);

  comMoveNo =
    moveNo;

  comConsecutivePasses = 0;

  currentPlayer =
    comLocalPlayer;

  drawFullScreen();

  Serial.printf(
    "COM MOVE #%u applied to local board.\n",
    comMoveNo);
}

void processReceivedComPass() {
  if (!comPassReceived) {
    return;
  }

  uint8_t passMoveNo =
    receivedPassMoveNo;

  uint8_t senderMac[6];

  memcpy(
    senderMac,
    receivedPassMac,
    6);

  comPassReceived = false;

  Serial.println();
  Serial.println("=== COM PASS RECEIVED ===");

  Serial.print("Sender MAC: ");
  printMacAddress(senderMac);
  Serial.println();

  Serial.printf(
    "Move number remains: %u\n",
    passMoveNo);

  if (
    !comLinked || comGameFinished) {
    Serial.println(
      "PASS ignored: COM game is not active.");

    return;
  }

  if (
    memcmp(
      senderMac,
      comPeerMac,
      6)
    != 0) {
    Serial.println(
      "PASS ignored: sender MAC does not match peer.");

    return;
  }

  if (passMoveNo != comMoveNo) {
    Serial.printf(
      "PASS ignored: local moveNo=%u\n",
      comMoveNo);

    return;
  }

  int8_t remotePlayer =
    -comLocalPlayer;

  // Confirm that the passing side really has no move.
  if (hasLegalMove(
        board,
        remotePlayer)) {
    Serial.printf(
      "PASS ignored: %s still has a legal move.\n",
      colorName(remotePlayer));

    return;
  }

  comConsecutivePasses++;

  Serial.printf(
    "%s PASS confirmed.\n",
    colorName(remotePlayer));

  bool localCanMove =
    hasLegalMove(
      board,
      comLocalPlayer);

  if (!localCanMove) {
    Serial.println(
      "Local side also has no legal move.");

    sendComGameEndPacket();
    finishComGame(false);
    return;
  }

  currentPlayer =
    comLocalPlayer;

  drawFullScreen();
}

void processReceivedComGameEnd() {
  if (!comGameEndReceived) {
    return;
  }

  uint8_t endMoveNo =
    receivedGameEndMoveNo;

  uint8_t senderMac[6];

  memcpy(
    senderMac,
    receivedGameEndMac,
    6);

  comGameEndReceived = false;

  Serial.println();
  Serial.println("=== COM GAME_END RECEIVED ===");

  Serial.print("Sender MAC: ");
  printMacAddress(senderMac);
  Serial.println();

  Serial.printf(
    "Final move number: %u\n",
    endMoveNo);

  if (
    !comLinked || comGameFinished) {
    return;
  }

  if (
    memcmp(
      senderMac,
      comPeerMac,
      6)
    != 0) {
    Serial.println(
      "GAME_END ignored: sender MAC does not match peer.");

    return;
  }

  if (endMoveNo != comMoveNo) {
    Serial.printf(
      "GAME_END ignored: local moveNo=%u\n",
      comMoveNo);

    return;
  }

  bool blackCanMove =
    hasLegalMove(
      board,
      BLACK);

  bool whiteCanMove =
    hasLegalMove(
      board,
      WHITE);

  if (
    blackCanMove || whiteCanMove) {
    Serial.println(
      "GAME_END ignored: a legal move still exists.");

    return;
  }

  finishComGame(true);
}




void handleBoardTouch(
  int screenX,
  int screenY) {
  if (
    gameOver || cpuThinking || currentPlayer != humanPlayer) {
    return;
  }

  if (
    screenX < BOARD_X || screenX >= BOARD_X + BOARD_SIZE || screenY < BOARD_Y || screenY >= BOARD_Y + BOARD_SIZE) {
    return;
  }

  int col =
    (screenX - BOARD_X) / CELL_SIZE;

  int row =
    (screenY - BOARD_Y) / CELL_SIZE;

  Serial.printf(
    "Human touch: row=%d col=%d\n",
    row,
    col);

  if (!isLegalMove(
        board,
        row,
        col,
        humanPlayer)) {
    return;
  }

  applyMove(
    board,
    row,
    col,
    humanPlayer);

  currentPlayer = cpuPlayer;

  drawFullScreen();
  checkNextTurn();
}

void changeHumanColor() {
  humanPlayer = -humanPlayer;
  cpuPlayer = -humanPlayer;

  Serial.println();
  Serial.println("=== COLOR CHANGED ===");

  Serial.printf(
    "Human: %s\n",
    colorName(humanPlayer));

  Serial.printf(
    "CPU  : %s\n",
    colorName(cpuPlayer));

  initializeGame();
}

// =====================================================
// Setup
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("=========================");
  Serial.println("MORI-I REVERSI");
  Serial.println("BLACK / WHITE EDITION");
  Serial.println("=========================");

  pinMode(PIN_TFT_CS, OUTPUT);
  pinMode(PIN_TOUCH_CS, OUTPUT);

  digitalWrite(PIN_TFT_CS, HIGH);
  digitalWrite(PIN_TOUCH_CS, HIGH);

  pinMode(PIN_TFT_LED, OUTPUT);
  digitalWrite(PIN_TFT_LED, HIGH);

  displaySPI.begin(
    PIN_SPI_SCK,
    PIN_SPI_MISO,
    PIN_SPI_MOSI,
    PIN_TFT_CS);

  tft.begin();
  tft.setRotation(1);

  touch.begin(displaySPI);
  touch.setRotation(1);

  espNowReady = initializeEspNow();

  if (!espNowReady) {
    Serial.println();
    Serial.println(
      "ESP-NOW is unavailable.");

    Serial.println(
      "Normal Reversi mode remains available.");
  }

  bool forceCalibration =
    startupForceCalibrationRequested();

  if (forceCalibration) {
    if (!waitForStartupTouchRelease()) {
      // Touch input remains active.
      // Calibration cannot be performed safely.
      while (true) {
        delay(1000);
      }
    }
    calibrateTouch();
  } else {
    calibrated = loadCalibration();

    if (!calibrated) {
      calibrateTouch();
    }
  }

  initializeGame();
}

// =====================================================
// Main loop
// =====================================================

void loop() {
  processComMode();

  // Process messages received from the COM peer.
  processReceivedComMove();
  processReceivedComPass();
  processReceivedComGameEnd();

  if (comState == COM_LINKED) {
    if (
      !comGameFinished && currentPlayer == comLocalPlayer && !comMoveInProgress) {
      // Keep each displayed move visible briefly.
      delay(600);

      performComLocalTurn();
    }

    delay(3);
    return;
  }

  // Pause normal game operation during COM negotiation.
  if (comState != COM_IDLE) {
    delay(3);
    return;
  }

  // CPU automatically moves whenever it is CPU's turn.
  if (
    currentPlayer == cpuPlayer && !cpuThinking && !gameOver) {
    delay(250);
    performCpuMove();
    return;
  }

  // 以下は既存処理のまま


  int touchX;
  int touchY;

  if (!getTouchPosition(touchX, touchY)) {
    delay(3);
    return;
  }

  Serial.printf(
    "Touch X=%d Y=%d\n",
    touchX,
    touchY);

  if (pointInRect(
        touchX,
        touchY,
        BUTTON_NEW)) {
    waitTouchRelease();
    initializeGame();
    return;
  }

  if (pointInRect(
        touchX,
        touchY,
        BUTTON_LEVEL)) {
    waitTouchRelease();

    aiLevel++;

    if (aiLevel > MAX_AI_LEVEL) {
      aiLevel = 1;
    }

    Serial.printf(
      "AI Level changed to %d\n",
      aiLevel);

    drawFullScreen();
    return;
  }

  if (pointInRect(
        touchX,
        touchY,
        BUTTON_COLOR)) {
    waitTouchRelease();
    changeHumanColor();
    return;
  }

  if (pointInRect(
        touchX,
        touchY,
        BUTTON_COM)) {
    waitTouchRelease();

    startComMode();

    return;
  }

  handleBoardTouch(
    touchX,
    touchY);

  waitTouchRelease();
}