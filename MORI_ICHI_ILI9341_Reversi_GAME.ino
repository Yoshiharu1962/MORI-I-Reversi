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

// =====================================================
// MORI-I pin assignment
// =====================================================

// Shared SPI
constexpr int PIN_SPI_SCK  = 4;
constexpr int PIN_SPI_MOSI = 5;
constexpr int PIN_SPI_MISO = 11;

// TFT
constexpr int PIN_TFT_CS  = 8;
constexpr int PIN_TFT_DC  = 6;
constexpr int PIN_TFT_RST = 7;
constexpr int PIN_TFT_LED = 1;

// Touch controller
constexpr int PIN_TOUCH_CS  = 13;
constexpr int PIN_TOUCH_IRQ = 16;

// =====================================================
// SPI, TFT and touch objects
// =====================================================

SPIClass displaySPI(FSPI);

Adafruit_ILI9341 tft(
  &displaySPI,
  PIN_TFT_DC,
  PIN_TFT_CS,
  PIN_TFT_RST
);

XPT2046_Touchscreen touch(
  PIN_TOUCH_CS,
  PIN_TOUCH_IRQ
);

Preferences preferences;

// =====================================================
// Screen layout
// =====================================================

constexpr int SCREEN_WIDTH  = 320;
constexpr int SCREEN_HEIGHT = 240;

constexpr int BOARD_X = 4;
constexpr int BOARD_Y = 8;

constexpr int CELL_SIZE  = 28;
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

const Rect BUTTON_NEW   = {236, 104, 80, 28};
const Rect BUTTON_LEVEL = {236, 138, 80, 28};
const Rect BUTTON_COLOR = {236, 172, 80, 28};
const Rect BUTTON_CAL   = {236, 206, 80, 28};

// =====================================================
// Touch calibration
// =====================================================

constexpr int CAL_MARGIN   = 20;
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
int8_t cpuPlayer   = WHITE;

// BLACK always moves first.
int8_t currentPlayer = BLACK;

int8_t board[8][8];

bool gameOver   = false;
bool cpuThinking = false;

// Default AI level
int aiLevel = 2;

// Search depth for each level
const int AI_DEPTHS[3] = {
  2,  // LEVEL 1
  4,  // LEVEL 2
  5   // LEVEL 3
};

uint32_t searchNodes  = 0;
uint32_t lastThinkTime = 0;

// =====================================================
// Eight search directions
// =====================================================

const int8_t DIR_X[8] = {
  -1, 0, 1,
  -1,    1,
  -1, 0, 1
};

const int8_t DIR_Y[8] = {
  -1, -1, -1,
   0,      0,
   1,  1,  1
};

// =====================================================
// Positional evaluation table
//
// Corners are very valuable.
// Squares next to an empty corner are dangerous.
// =====================================================

const int16_t POSITION_WEIGHT[8][8] = {
  { 120, -30,  20,   5,   5,  20, -30, 120 },
  { -30, -50,  -5,  -5,  -5,  -5, -50, -30 },
  {  20,  -5,  15,   3,   3,  15,  -5,  20 },
  {   5,  -5,   3,   3,   3,   3,  -5,   5 },
  {   5,  -5,   3,   3,   3,   3,  -5,   5 },
  {  20,  -5,  15,   3,   3,  15,  -5,  20 },
  { -30, -50,  -5,  -5,  -5,  -5, -50, -30 },
  { 120, -30,  20,   5,   5,  20, -30, 120 }
};

// =====================================================
// Utility functions
// =====================================================

bool pointInRect(int x, int y, const Rect &rect)
{
  return (
    x >= rect.x &&
    x < rect.x + rect.w &&
    y >= rect.y &&
    y < rect.y + rect.h
  );
}

bool insideBoard(int row, int col)
{
  return (
    row >= 0 &&
    row < 8 &&
    col >= 0 &&
    col < 8
  );
}

void copyBoard(
  const int8_t source[8][8],
  int8_t destination[8][8]
)
{
  memcpy(destination, source, sizeof(board));
}

const char *colorName(int8_t player)
{
  return (player == BLACK) ? "BLACK" : "WHITE";
}

// =====================================================
// Touch calibration
// =====================================================

void drawCalibrationTarget(
  int x,
  int y,
  const char *message
)
{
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
    ILI9341_YELLOW
  );

  tft.drawLine(
    x,
    y - 14,
    x,
    y + 14,
    ILI9341_YELLOW
  );
}

bool startupForceCalibrationRequested()
{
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
        "Startup touch held for 2 seconds."
    );

    Serial.println(
        "Forced calibration requested."
    );

    return true;
}

bool waitForStartupTouchRelease()
{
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
            millis() - releaseStart >=
            FORCE_CAL_RELEASE_TIMEOUT_MS
        ) {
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
                "Touch release timeout."
            );

            Serial.println(
                "Touch panel or touch input may be faulty."
            );

            return false;
        }

        delay(10);
    }

    delay(300);

    return true;
}

TS_Point readStableTouch()
{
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
    touch.touched() &&
    sampleCount < SAMPLE_COUNT
  ) {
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
    sumZ / sampleCount
  );
}

void saveCalibration()
{
  preferences.begin("MORI_TOUCH", false);

  preferences.putInt("xmin", rawXMin);
  preferences.putInt("xmax", rawXMax);
  preferences.putInt("ymin", rawYMin);
  preferences.putInt("ymax", rawYMax);
  preferences.putBool("valid", true);

  preferences.end();

  Serial.println("Calibration data saved.");
}

bool loadCalibration()
{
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
    rawXMin == rawXMax ||
    rawYMin == rawYMax
  ) {
    return false;
  }

  Serial.println("Calibration data loaded.");

  Serial.printf(
    "X range: %d to %d\n",
    rawXMin,
    rawXMax
  );

  Serial.printf(
    "Y range: %d to %d\n",
    rawYMin,
    rawYMax
  );

  return true;
}

void calibrateTouch()
{
  TS_Point topLeft;
  TS_Point topRight;
  TS_Point bottomRight;
  TS_Point bottomLeft;

  drawCalibrationTarget(
    CAL_MARGIN,
    CAL_MARGIN,
    "Touch LEFT TOP"
  );

  topLeft = readStableTouch();

  drawCalibrationTarget(
    tft.width() - CAL_MARGIN,
    CAL_MARGIN,
    "Touch RIGHT TOP"
  );

  topRight = readStableTouch();

  drawCalibrationTarget(
    tft.width() - CAL_MARGIN,
    tft.height() - CAL_MARGIN,
    "Touch RIGHT BOTTOM"
  );

  bottomRight = readStableTouch();

  drawCalibrationTarget(
    CAL_MARGIN,
    tft.height() - CAL_MARGIN,
    "Touch LEFT BOTTOM"
  );

  bottomLeft = readStableTouch();

  rawXMin = (
    topLeft.x +
    bottomLeft.x
  ) / 2;

  rawXMax = (
    topRight.x +
    bottomRight.x
  ) / 2;

  rawYMin = (
    topLeft.y +
    topRight.y
  ) / 2;

  rawYMax = (
    bottomLeft.y +
    bottomRight.y
  ) / 2;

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

int rawToScreenX(int rawX)
{
  long screenX = map(
    rawX,
    rawXMin,
    rawXMax,
    CAL_MARGIN,
    tft.width() - CAL_MARGIN
  );

  return constrain(
    screenX,
    0,
    tft.width() - 1
  );
}

int rawToScreenY(int rawY)
{
  long screenY = map(
    rawY,
    rawYMin,
    rawYMax,
    CAL_MARGIN,
    tft.height() - CAL_MARGIN
  );

  return constrain(
    screenY,
    0,
    tft.height() - 1
  );
}

bool getTouchPosition(int &screenX, int &screenY)
{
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

void waitTouchRelease()
{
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
  int dy
)
{
  int currentRow = row + dy;
  int currentCol = col + dx;

  int8_t opponent = -player;
  int count = 0;

  while (
    insideBoard(currentRow, currentCol) &&
    position[currentRow][currentCol] == opponent
  ) {
    count++;

    currentRow += dy;
    currentCol += dx;
  }

  if (
    count > 0 &&
    insideBoard(currentRow, currentCol) &&
    position[currentRow][currentCol] == player
  ) {
    return count;
  }

  return 0;
}

bool isLegalMove(
  const int8_t position[8][8],
  int row,
  int col,
  int8_t player
)
{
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
      DIR_Y[direction]
    );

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
  int8_t player
)
{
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
      dy
    );

    for (int step = 1; step <= flips; step++) {
      position[row + dy * step][col + dx * step] = player;
    }

    totalFlipped += flips;
  }

  return totalFlipped;
}

bool hasLegalMove(
  const int8_t position[8][8],
  int8_t player
)
{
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
  int8_t player
)
{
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
  int8_t player
)
{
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
  const int8_t position[8][8]
)
{
  return (
    !hasLegalMove(position, BLACK) &&
    !hasLegalMove(position, WHITE)
  );
}

// =====================================================
// Board evaluation
//
// Positive score means the position is good for CPU.
// Negative score means the position is good for human.
// =====================================================

int evaluateBoard(
  const int8_t position[8][8]
)
{
  int score = 0;

  int cpuPieces   = 0;
  int humanPieces = 0;

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (position[row][col] == cpuPlayer) {
        score += POSITION_WEIGHT[row][col];
        cpuPieces++;
      }
      else if (position[row][col] == humanPlayer) {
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
  }
  else {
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
  int beta
)
{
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
      beta
    );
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
          player
        );

        int score = minimax(
          nextBoard,
          depth - 1,
          -player,
          alpha,
          beta
        );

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
        player
      );

      int score = minimax(
        nextBoard,
        depth - 1,
        -player,
        alpha,
        beta
      );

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

bool findBestMove(
  const int8_t position[8][8],
  int depth,
  int &bestRow,
  int &bestCol,
  int &bestScore
)
{
  bool found = false;

  bestRow   = -1;
  bestCol   = -1;
  bestScore = -1000000;

  // Search corners first to improve alpha-beta pruning.
  const int preferredMoves[4][2] = {
    {0, 0},
    {0, 7},
    {7, 0},
    {7, 7}
  };

  for (int index = 0; index < 4; index++) {
    int row = preferredMoves[index][0];
    int col = preferredMoves[index][1];

    if (!isLegalMove(position, row, col, cpuPlayer)) {
      continue;
    }

    int8_t nextBoard[8][8];
    copyBoard(position, nextBoard);

    applyMove(
      nextBoard,
      row,
      col,
      cpuPlayer
    );

    int score = minimax(
      nextBoard,
      depth - 1,
      humanPlayer,
      -1000000,
      1000000
    );

    if (!found || score > bestScore) {
      found = true;

      bestScore = score;
      bestRow   = row;
      bestCol   = col;
    }
  }

  // Search all non-corner moves.
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      bool corner =
        (row == 0 || row == 7) &&
        (col == 0 || col == 7);

      if (corner) {
        continue;
      }

      if (!isLegalMove(position, row, col, cpuPlayer)) {
        continue;
      }

      int8_t nextBoard[8][8];
      copyBoard(position, nextBoard);

      applyMove(
        nextBoard,
        row,
        col,
        cpuPlayer
      );

      int score = minimax(
        nextBoard,
        depth - 1,
        humanPlayer,
        -1000000,
        1000000
      );

      if (!found || score > bestScore) {
        found = true;

        bestScore = score;
        bestRow   = row;
        bestCol   = col;
      }
    }
  }

  return found;
}

// =====================================================
// Drawing functions
// =====================================================

void drawButton(
  const Rect &rect,
  const char *label,
  uint16_t color
)
{
  tft.fillRoundRect(
    rect.x,
    rect.y,
    rect.w,
    rect.h,
    4,
    color
  );

  tft.drawRoundRect(
    rect.x,
    rect.y,
    rect.w,
    rect.h,
    4,
    ILI9341_WHITE
  );

  tft.setTextSize(1);
  tft.setTextColor(ILI9341_BLACK);

  int labelWidth = strlen(label) * 6;

  int textX =
    rect.x +
    (rect.w - labelWidth) / 2;

  int textY =
    rect.y +
    (rect.h - 8) / 2;

  tft.setCursor(textX, textY);
  tft.print(label);
}

void drawBoardGrid()
{
  tft.fillRect(
    BOARD_X,
    BOARD_Y,
    BOARD_SIZE,
    BOARD_SIZE,
    ILI9341_DARKGREEN
  );

  for (int index = 0; index <= 8; index++) {
    int x =
      BOARD_X +
      index * CELL_SIZE;

    int y =
      BOARD_Y +
      index * CELL_SIZE;

    tft.drawLine(
      x,
      BOARD_Y,
      x,
      BOARD_Y + BOARD_SIZE,
      ILI9341_BLACK
    );

    tft.drawLine(
      BOARD_X,
      y,
      BOARD_X + BOARD_SIZE,
      y,
      ILI9341_BLACK
    );
  }
}

void drawPiece(
  int row,
  int col,
  int8_t player
)
{
  int centerX =
    BOARD_X +
    col * CELL_SIZE +
    CELL_SIZE / 2;

  int centerY =
    BOARD_Y +
    row * CELL_SIZE +
    CELL_SIZE / 2;

  if (player == BLACK) {
    tft.fillCircle(
      centerX,
      centerY,
      11,
      ILI9341_BLACK
    );

    tft.drawCircle(
      centerX,
      centerY,
      11,
      ILI9341_DARKGREY
    );
  }
  else if (player == WHITE) {
    tft.fillCircle(
      centerX,
      centerY,
      11,
      ILI9341_WHITE
    );

    tft.drawCircle(
      centerX,
      centerY,
      11,
      ILI9341_LIGHTGREY
    );
  }
}

void drawLegalMark(
  int row,
  int col
)
{
  int centerX =
    BOARD_X +
    col * CELL_SIZE +
    CELL_SIZE / 2;

  int centerY =
    BOARD_Y +
    row * CELL_SIZE +
    CELL_SIZE / 2;

  tft.fillCircle(
    centerX,
    centerY,
    3,
    ILI9341_YELLOW
  );
}

void drawBoard()
{
  drawBoardGrid();

  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      if (board[row][col] != EMPTY) {
        drawPiece(
          row,
          col,
          board[row][col]
        );
      }
      else if (
        !gameOver &&
        currentPlayer == humanPlayer &&
        isLegalMove(
          board,
          row,
          col,
          humanPlayer
        )
      ) {
        drawLegalMark(row, col);
      }
    }
  }
}

void drawPanel()
{
  tft.fillRect(
    PANEL_X,
    0,
    SCREEN_WIDTH - PANEL_X,
    SCREEN_HEIGHT,
    ILI9341_NAVY
  );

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

  if (gameOver) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("GAME OVER");
  }
  else if (cpuThinking) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("THINKING");
  }
  else if (currentPlayer == humanPlayer) {
    tft.setTextColor(ILI9341_GREEN);
    tft.print("YOUR TURN");
  }
  else {
    tft.setTextColor(ILI9341_YELLOW);
    tft.print("CPU TURN");
  }

  char buttonText[16];

  drawButton(
    BUTTON_NEW,
    "NEW GAME",
    ILI9341_GREEN
  );

  snprintf(
    buttonText,
    sizeof(buttonText),
    "LEVEL %d",
    aiLevel
  );

  drawButton(
    BUTTON_LEVEL,
    buttonText,
    ILI9341_ORANGE
  );

  snprintf(
    buttonText,
    sizeof(buttonText),
    "YOU %s",
    colorName(humanPlayer)
  );

  drawButton(
    BUTTON_COLOR,
    buttonText,
    ILI9341_YELLOW
  );

  drawButton(
    BUTTON_CAL,
    "CALIBRATE",
    ILI9341_CYAN
  );
}

void drawFullScreen()
{
  tft.fillScreen(ILI9341_BLACK);

  drawBoard();
  drawPanel();
}

void showTemporaryMessage(
  const char *line1,
  const char *line2,
  uint16_t color,
  uint32_t duration
)
{
  tft.fillRoundRect(
    35,
    80,
    250,
    80,
    8,
    ILI9341_BLACK
  );

  tft.drawRoundRect(
    35,
    80,
    250,
    80,
    8,
    color
  );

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

void initializeGame()
{
  memset(board, 0, sizeof(board));

  board[3][3] = WHITE;
  board[3][4] = BLACK;
  board[4][3] = BLACK;
  board[4][4] = WHITE;

  // BLACK always starts.
  currentPlayer = BLACK;

  gameOver    = false;
  cpuThinking = false;

  searchNodes   = 0;
  lastThinkTime = 0;

  Serial.println();
  Serial.println("=== NEW GAME ===");

  Serial.printf(
    "Human: %s\n",
    colorName(humanPlayer)
  );

  Serial.printf(
    "CPU  : %s\n",
    colorName(cpuPlayer)
  );

  Serial.printf(
    "Level: %d\n",
    aiLevel
  );

  drawFullScreen();
}

void finishGame()
{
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
    cpuCount
  );

  Serial.println();
  Serial.println("=== GAME OVER ===");

  Serial.printf(
    "BLACK: %d\n",
    blackCount
  );

  Serial.printf(
    "WHITE: %d\n",
    whiteCount
  );

  if (humanCount > cpuCount) {
    showTemporaryMessage(
      "YOU WIN!",
      scoreText,
      ILI9341_GREEN,
      3000
    );
  }
  else if (cpuCount > humanCount) {
    showTemporaryMessage(
      "MORI-I WINS",
      scoreText,
      ILI9341_RED,
      3000
    );
  }
  else {
    showTemporaryMessage(
      "DRAW GAME",
      scoreText,
      ILI9341_YELLOW,
      3000
    );
  }
}

void checkNextTurn()
{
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
        1200
      );
    }
    else {
      showTemporaryMessage(
        "CPU PASS",
        "YOUR TURN",
        ILI9341_YELLOW,
        1200
      );
    }

    currentPlayer = -currentPlayer;
  }

  drawFullScreen();
}

void performCpuMove()
{
  if (
    gameOver ||
    currentPlayer != cpuPlayer
  ) {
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
    bestScore
  );

  lastThinkTime =
    millis() - startTime;

  Serial.println();
  Serial.println("=== MORI-I CPU MOVE ===");

  Serial.printf(
    "CPU color    : %s\n",
    colorName(cpuPlayer)
  );

  Serial.printf(
    "Level        : %d\n",
    aiLevel
  );

  Serial.printf(
    "Depth        : %d\n",
    depth
  );

  Serial.printf(
    "Move         : row=%d col=%d\n",
    bestRow,
    bestCol
  );

  Serial.printf(
    "Score        : %d\n",
    bestScore
  );

  Serial.printf(
    "Nodes        : %lu\n",
    static_cast<unsigned long>(searchNodes)
  );

  Serial.printf(
    "Thinking ms  : %lu\n",
    static_cast<unsigned long>(lastThinkTime)
  );

  if (found) {
    applyMove(
      board,
      bestRow,
      bestCol,
      cpuPlayer
    );
  }

  cpuThinking = false;
  currentPlayer = humanPlayer;

  drawFullScreen();
  checkNextTurn();
}

void handleBoardTouch(
  int screenX,
  int screenY
)
{
  if (
    gameOver ||
    cpuThinking ||
    currentPlayer != humanPlayer
  ) {
    return;
  }

  if (
    screenX < BOARD_X ||
    screenX >= BOARD_X + BOARD_SIZE ||
    screenY < BOARD_Y ||
    screenY >= BOARD_Y + BOARD_SIZE
  ) {
    return;
  }

  int col =
    (screenX - BOARD_X) /
    CELL_SIZE;

  int row =
    (screenY - BOARD_Y) /
    CELL_SIZE;

  Serial.printf(
    "Human touch: row=%d col=%d\n",
    row,
    col
  );

  if (!isLegalMove(
    board,
    row,
    col,
    humanPlayer
  )) {
    return;
  }

  applyMove(
    board,
    row,
    col,
    humanPlayer
  );

  currentPlayer = cpuPlayer;

  drawFullScreen();
  checkNextTurn();
}

void changeHumanColor()
{
  humanPlayer = -humanPlayer;
  cpuPlayer   = -humanPlayer;

  Serial.println();
  Serial.println("=== COLOR CHANGED ===");

  Serial.printf(
    "Human: %s\n",
    colorName(humanPlayer)
  );

  Serial.printf(
    "CPU  : %s\n",
    colorName(cpuPlayer)
  );

  initializeGame();
}

// =====================================================
// Setup
// =====================================================

void setup()
{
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
    PIN_TFT_CS
  );

  tft.begin();
  tft.setRotation(1);

  touch.begin(displaySPI);
  touch.setRotation(1);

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
  }
  else {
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

void loop()
{
  // CPU automatically moves whenever it is CPU's turn.
  if (
    currentPlayer == cpuPlayer &&
    !cpuThinking &&
    !gameOver
  ) {
    delay(250);
    performCpuMove();
    return;
  }

  int touchX;
  int touchY;

  if (!getTouchPosition(touchX, touchY)) {
    delay(3);
    return;
  }

  Serial.printf(
    "Touch X=%d Y=%d\n",
    touchX,
    touchY
  );

  if (pointInRect(
    touchX,
    touchY,
    BUTTON_NEW
  )) {
    waitTouchRelease();
    initializeGame();
    return;
  }

  if (pointInRect(
    touchX,
    touchY,
    BUTTON_LEVEL
  )) {
    waitTouchRelease();

    aiLevel++;

    if (aiLevel > 3) {
      aiLevel = 1;
    }

    Serial.printf(
      "AI Level changed to %d\n",
      aiLevel
    );

    drawFullScreen();
    return;
  }

  if (pointInRect(
    touchX,
    touchY,
    BUTTON_COLOR
  )) {
    waitTouchRelease();
    changeHumanColor();
    return;
  }

  if (pointInRect(
    touchX,
    touchY,
    BUTTON_CAL
  )) {
    waitTouchRelease();

    calibrateTouch();
    drawFullScreen();

    return;
  }

  handleBoardTouch(
    touchX,
    touchY
  );

  waitTouchRelease();
}