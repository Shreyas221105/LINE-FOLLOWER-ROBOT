/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_LPUART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ============================================================================
// LINE FOLLOWER - STM32G474RE FIRMWARE WITH NON-BLOCKING NDJSON TELEMETRY
//
// Preserves all original hardware mappings, PD equation, and single-char
// UART commands, while adding:
//   - Non-blocking interrupt-driven USART1 TX/RX + non-blocking LPUART1 TX
//   - Structured NDJSON v1 telemetry (hello, telemetry, params, ack, event)
//   - Safe multi-byte command parser (:SET, :TELEM, :RATE, :RESET, :PING, :PARAMS)
//   - Emergency abort during Motor Test + optional comms watchdog timeout
//
// UART commands (BLE via ESP32 on USART1, or ST-LINK VCP on LPUART1):
//   g = go      x = stop/E-stop  0 = sensor test   1 = motor test
//   2 = encoder test             3 = RUN (line following)
//   + / - = base speed +5/-5     q / a = Kp +0.5/-0.5   w / s = Kd +1/-1
//   c = clear encoder counts     e = print encoders      i = print IR sensors
//   ? = print parameters         \x18 = immediate E-stop
// ============================================================================

/* ---------------- Modes ---------------------------------------------- */
#define MODE_SENSOR_TEST   0
#define MODE_MOTOR_TEST    1
#define MODE_ENCODER_CAL   2
#define MODE_RUN           3
#define MODE_MANUAL        4
#define START_MODE         MODE_RUN      /* robot stays idle until button / 'g' */

/* ---------------- Firmware compile-time defaults ---------------------- */
#define USE_VCP                 1        /* 1 = mirror output on ST-LINK USB VCP */
#define BLACK_IS_HIGH           1        /* RLS08: ~3.2 V on black, ~0 V white   */
#define LEFT_INVERT             0
#define RIGHT_INVERT            0
#define DEFAULT_LEFT_TRIM       1.00f
#define DEFAULT_RIGHT_TRIM      1.00f
#define DEFAULT_MOTOR_MIN_PCT   58.0f    /* duty % where wheel reliably spins on floor */
#define DEFAULT_MOTOR_MAX_PCT   100.0f   /* maximum allowed duty %               */
#define MOTOR_TEST_PCT          80.0f    /* duty used in motor tests T0..T3      */
#define PULSES_PER_REV          20.0f    /* encoder pulses per wheel revolution  */
#define WHEEL_DIAMETER_MM       65.0f
#define DEFAULT_SEARCH_SPEED    55.0f    /* spin recovery speed (~81% PWM)       */
#define DEFAULT_REVERSE_SPEED   85.0f    /* high enough to overcome reverse friction */
#define DEFAULT_STOP_ALL_BLACK  0
#define DEFAULT_BASE_SPEED      65.0f
#define DEFAULT_KP              6.0f
#define DEFAULT_KD              15.0f
#define DEFAULT_SHARP_THR       5.0f
#define DEFAULT_SHARP_SPD       45.0f    /* controlled pivot speed (~77% PWM)    */
#define DEFAULT_TURN90_ENABLED  1U       /* 1 = detect & pivot on 90-deg L/R corners */
#define DEFAULT_TURN90_MIN_MS   180UL    /* min hold before allowing center align exit */
#define DEFAULT_TURN90_MAX_MS   950UL    /* max pivot safety timeout                 */
#define DEFAULT_JUNC_PROBE_MS   110UL    /* forward probe window to check straight   */
#define DEFAULT_OBS_ENABLED     1U       /* 1 = HC-SR04 obstacle stop enabled        */
#define DEFAULT_OBS_STOP_CM     18.0f    /* obstacle threshold in cm                 */
#define DEFAULT_OBS_AUTO_RES    1U       /* 1 = resume automatically when cleared    */
#define TRIG_PORT               GPIOB    /* Arduino A3 -> PB0                        */
#define TRIG_PIN                GPIO_PIN_0
#define ECHO_PORT               GPIOA    /* Arduino A2 -> PA4 (TT_a: 3.3V max!)      */
#define ECHO_PIN                GPIO_PIN_4
#define BUZZER_PORT             GPIOC    /* Arduino A4 -> PC1 (TIM1_CH2 / GPIO)      */
#define BUZZER_PIN              GPIO_PIN_1
#define DEFAULT_BUZZER_MODE     3U       /* 0=OFF, 1=Active(DC), 2=Passive(2.4k), 3=DualAuto */
#define DEFAULT_TELEM_ENABLED   1
#define DEFAULT_TELEM_HZ        15U
#define DEFAULT_WDOG_MS         0UL      /* 0 = disabled for standalone button   */
#define ENC_MIN_GAP_CYC         510000UL /* encoder debounce: 3 ms at 170 MHz    */

/* ---------------- Fixed hardware constants ---------------------------- */
#define NUM_SENSORS        8
#define PWM_ARR            999           /* must equal TIM2/TIM3 Counter Period  */
#define LOOP_MS            5             /* 200 Hz PD control loop period        */
#define SIDE_LEFT          0
#define SIDE_RIGHT         1

#define TX_BUF_SIZE        2048U
#define TX_CHUNK_SIZE      128U
#define RX_BUF_SIZE        256U
#define CMD_LINE_MAX       160U
#define CMD_LINE_TIMEOUT   250UL

typedef struct { GPIO_TypeDef *port; uint16_t pin; } Pin_t;

/* RLS08 D1..D8 -> PA10, PB3, PB5, PB4, PA8, PA9, PC7, PB6 (left to right) */
static const Pin_t irPins[NUM_SENSORS] = {
  {GPIOA, GPIO_PIN_10}, {GPIOB, GPIO_PIN_3}, {GPIOB, GPIO_PIN_5}, {GPIOB, GPIO_PIN_4},
  {GPIOA, GPIO_PIN_8},  {GPIOA, GPIO_PIN_9}, {GPIOC, GPIO_PIN_7}, {GPIOB, GPIO_PIN_6}
};
/* Negative = line on the left, positive = line on the right */
static const float irWeights[NUM_SENSORS] = {-7, -5, -3, -1, 1, 3, 5, 7};

/* ---------------- Runtime parameters & state -------------------------- */
static volatile uint32_t encLeft = 0, encRight = 0;
static volatile uint8_t  running = 0;
static uint8_t  appMode = START_MODE;

static float    kp = DEFAULT_KP;
static float    kd = DEFAULT_KD;
static float    baseSpeed = DEFAULT_BASE_SPEED;
static float    searchSpeed = DEFAULT_SEARCH_SPEED;
static float    reverseSpeed = DEFAULT_REVERSE_SPEED;
static float    motorMinPct = DEFAULT_MOTOR_MIN_PCT;
static float    motorMaxPct = DEFAULT_MOTOR_MAX_PCT;
static float    leftTrim = DEFAULT_LEFT_TRIM;
static float    rightTrim = DEFAULT_RIGHT_TRIM;
static uint8_t  leftInvert = LEFT_INVERT;
static uint8_t  rightInvert = RIGHT_INVERT;
static float    sharpTurnThr = DEFAULT_SHARP_THR;
static float    sharpTurnSpd = DEFAULT_SHARP_SPD;
static uint8_t  turn90Enabled = DEFAULT_TURN90_ENABLED;
static uint32_t turn90MaxMs = DEFAULT_TURN90_MAX_MS;
static uint32_t juncProbeMs = DEFAULT_JUNC_PROBE_MS;
static int8_t   turn90Dir = 0;         /* -1 = 90-deg left, +1 = 90-deg right, 0 = none */
static uint32_t turn90StartMs = 0;
static uint8_t  turn90SawClear = 0;    /* 1 once sensor bar swept off corner edge  */
static int8_t   juncDir = 0;           /* -1 = left branch, +1 = right, 0 = none   */
static uint32_t juncStartMs = 0;
static uint32_t juncIgnoreUntilMs = 0; /* brief cooldown after passing a grid T-junction */
static uint8_t  obstacleEnabled = DEFAULT_OBS_ENABLED;
static float    obstacleStopCm = DEFAULT_OBS_STOP_CM;
static uint8_t  obstacleAutoResume = DEFAULT_OBS_AUTO_RES;
static uint8_t  stopOnAllBlack = DEFAULT_STOP_ALL_BLACK;
static uint8_t  telemEnabled = DEFAULT_TELEM_ENABLED;
static uint8_t  telemRateHz = DEFAULT_TELEM_HZ;
static uint32_t commsTimeoutMs = DEFAULT_WDOG_MS;
static float    manualLeftPct = 0.0f;
static float    manualRightPct = 0.0f;

static float    lastError = 0.0f, prevError = 0.0f;
static GPIO_PinState btnIdle;
static uint32_t encLastL = 0, encLastR = 0;
static uint32_t lastCommsRxMs = 0;
static uint8_t  motorTestAbort = 0;

/* ---------------- Non-blocking Ultrasonic State (PB0=A3, PA4=A2) ------ */
static volatile uint32_t echoRiseCyc = 0;
static volatile uint8_t  echoWaitFall = 0;
static volatile uint32_t echoLastUs = 0;
static volatile uint32_t echoLastMs = 0;
static volatile uint8_t  echoUpdated = 0;
static float    obstacleDistCm = 0.0f;
static uint8_t  ultraValid = 0;
static uint8_t  obstacleDetected = 0;
static uint8_t  obsHitCount = 0;
static uint8_t  obsClearCount = 0;
static uint8_t  obsPausedRun = 0;

/* ---------------- Non-blocking Buzzer Alert (PC1 = Arduino A4) -------- */
static TIM_HandleTypeDef htim1Buz;
static uint8_t  buzzerMode = DEFAULT_BUZZER_MODE;
static uint8_t  buzzerPinState = 0;  /* 0=LOW, 1=DC HIGH, 2=TIM1_CH2 2.4kHz PWM */
static uint8_t  buzzerActive = 0;
static uint32_t buzzerTestUntilMs = 0;
static uint8_t  buzzerTestReq = 0;
static uint32_t buzzerPhaseStartMs = 0;

/* ---------------- Live telemetry snapshot ----------------------------- */
typedef struct {
  uint8_t  sensors[NUM_SENSORS];
  uint8_t  sensorCount;
  float    error;
  float    previousError;
  float    deltaError;
  float    pTerm;
  float    dTerm;
  float    correction;
  float    effBaseSpeed;
  float    leftReq;
  float    rightReq;
  float    leftPwm;
  float    rightPwm;
  int8_t   leftDir;     /* 1=FWD, -1=REV, 0=STOP */
  int8_t   rightDir;
  uint8_t  satL;
  uint8_t  satR;
  uint8_t  arming;
  const char *robotState;
} TeleSnap_t;

static TeleSnap_t snap = {
  .robotState = "IDLE"
};
static uint32_t telemSeq = 0;

/* ---------------- Non-blocking UART TX/RX rings ----------------------- */
static uint8_t  usart1RxByte = 0;
static volatile uint8_t  rxRing[RX_BUF_SIZE];
static volatile uint16_t rxHead = 0, rxTail = 0;

static uint8_t  tx1Ring[TX_BUF_SIZE];
static volatile uint16_t tx1Head = 0, tx1Tail = 0;
static volatile uint8_t  tx1Busy = 0;
static uint8_t  tx1Chunk[TX_CHUNK_SIZE];

#if USE_VCP
static uint8_t  vcpRing[TX_BUF_SIZE];
static uint16_t vcpHead = 0, vcpTail = 0;
#endif

static char     cmdLine[CMD_LINE_MAX];
static uint16_t cmdLineLen = 0;
static uint8_t  cmdLineMode = 0;
static uint32_t cmdLineStartMs = 0;

static uint16_t Uart1TxFree(void)
{
  uint16_t used = (uint16_t)((tx1Head - tx1Tail) & (TX_BUF_SIZE - 1U));
  return (uint16_t)(TX_BUF_SIZE - 1U - used);
}

static void Uart1KickTx(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (tx1Busy || tx1Head == tx1Tail) {
    if (!primask) __enable_irq();
    return;
  }
  uint16_t tail = tx1Tail;
  uint16_t head = tx1Head;
  uint16_t avail = (head >= tail) ? (uint16_t)(head - tail) : (uint16_t)(TX_BUF_SIZE - tail);
  if (avail > TX_CHUNK_SIZE) avail = TX_CHUNK_SIZE;
  for (uint16_t i = 0; i < avail; i++) {
    tx1Chunk[i] = tx1Ring[tail + i];
  }
  tx1Tail = (uint16_t)((tail + avail) & (TX_BUF_SIZE - 1U));
  tx1Busy = 1;
  if (!primask) __enable_irq();

  if (HAL_UART_Transmit_IT(&huart1, tx1Chunk, avail) != HAL_OK) {
    tx1Busy = 0;
  }
}

static uint8_t Uart1Queue(const char *s, uint16_t len, uint8_t dropIfLow)
{
  if (len == 0) return 1;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint16_t freeBytes = Uart1TxFree();
  if (dropIfLow) {
    if (freeBytes < (uint16_t)(len + 160U)) {
      if (!primask) __enable_irq();
      return 0;
    }
  } else if (freeBytes < len) {
    len = freeBytes;
  }
  for (uint16_t i = 0; i < len; i++) {
    tx1Ring[tx1Head] = (uint8_t)s[i];
    tx1Head = (uint16_t)((tx1Head + 1U) & (TX_BUF_SIZE - 1U));
  }
  if (!primask) __enable_irq();
  Uart1KickTx();
  return 1;
}

#if USE_VCP
static void VcpQueue(const char *s, uint16_t len, uint8_t dropIfLow)
{
  uint16_t used = (uint16_t)((vcpHead - vcpTail) & (TX_BUF_SIZE - 1U));
  uint16_t freeBytes = (uint16_t)(TX_BUF_SIZE - 1U - used);
  if (dropIfLow) {
    if (freeBytes < (uint16_t)(len + 160U)) return;
  } else if (freeBytes < len) {
    len = freeBytes;
  }
  for (uint16_t i = 0; i < len; i++) {
    vcpRing[vcpHead] = (uint8_t)s[i];
    vcpHead = (uint16_t)((vcpHead + 1U) & (TX_BUF_SIZE - 1U));
  }
}

static void VcpPumpTx(void)
{
  uint8_t budget = 48;
  while (vcpHead != vcpTail && budget--) {
    if (!__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_TXE)) break;
    hlpuart1.Instance->TDR = vcpRing[vcpTail];
    vcpTail = (uint16_t)((vcpTail + 1U) & (TX_BUF_SIZE - 1U));
  }
}
#else
static void VcpPumpTx(void) {}
#endif

static void LogRaw(const char *s, uint8_t dropIfLow)
{
  uint16_t len = (uint16_t)strlen(s);
  Uart1Queue(s, len, dropIfLow);
#if USE_VCP
  VcpQueue(s, len, dropIfLow);
  VcpPumpTx();
#endif
}

static void Log(const char *s)
{
  LogRaw(s, 0);
}

static void RxPush(uint8_t b)
{
  uint16_t next = (uint16_t)((rxHead + 1U) & (RX_BUF_SIZE - 1U));
  if (next != rxTail) {
    rxRing[rxHead] = b;
    rxHead = next;
  }
}

static uint8_t RxPop(uint8_t *out)
{
  if (rxHead == rxTail) return 0;
  *out = rxRing[rxTail];
  rxTail = (uint16_t)((rxTail + 1U) & (RX_BUF_SIZE - 1U));
  return 1;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    tx1Busy = 0;
    Uart1KickTx();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    RxPush(usart1RxByte);
    HAL_UART_Receive_IT(&huart1, &usart1RxByte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    HAL_UART_Receive_IT(&huart1, &usart1RxByte, 1);
  }
}

static void PollVcpRx(void)
{
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_RXNE)) {
    uint8_t b = (uint8_t)(hlpuart1.Instance->RDR & 0xFFU);
    RxPush(b);
  }
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_ORE)) __HAL_UART_CLEAR_OREFLAG(&hlpuart1);
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_FE))  __HAL_UART_CLEAR_FEFLAG(&hlpuart1);
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_NE))  __HAL_UART_CLEAR_NEFLAG(&hlpuart1);
}

/* ---------------- Fixed-point & parsing helpers (nano.specs safe) ----- */
static void FmtFix2(char *dst, size_t sz, float v)
{
  int32_t scaled = (int32_t)lroundf(v * 100.0f);
  const char *sign = "";
  if (scaled < 0) {
    sign = "-";
    scaled = -scaled;
  }
  snprintf(dst, sz, "%s%ld.%02ld", sign, (long)(scaled / 100L), (long)(scaled % 100L));
}

static void FmtFix1(char *dst, size_t sz, float v)
{
  int32_t scaled = (int32_t)lroundf(v * 10.0f);
  const char *sign = "";
  if (scaled < 0) {
    sign = "-";
    scaled = -scaled;
  }
  snprintf(dst, sz, "%s%ld.%01ld", sign, (long)(scaled / 10L), (long)(scaled % 10L));
}

static uint8_t ParseFloatStr(const char *s, float *out)
{
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return 0;
  float sign = 1.0f;
  if (*s == '-') { sign = -1.0f; s++; }
  else if (*s == '+') { s++; }

  uint8_t hasDigit = 0;
  double val = 0.0;
  while (*s >= '0' && *s <= '9') {
    hasDigit = 1;
    val = val * 10.0 + (double)(*s - '0');
    s++;
  }
  if (*s == '.') {
    s++;
    double scale = 0.1;
    while (*s >= '0' && *s <= '9') {
      hasDigit = 1;
      val += (double)(*s - '0') * scale;
      scale *= 0.1;
      s++;
    }
  }
  while (*s == ' ' || *s == '\t') s++;
  if (!hasDigit || *s != '\0') return 0;
  *out = (float)(sign * val);
  return 1;
}

static float ClampF(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static const char *ModeStr(uint8_t m)
{
  switch (m) {
    case MODE_SENSOR_TEST: return "SENSOR_TEST";
    case MODE_MOTOR_TEST:  return "MOTOR_TEST";
    case MODE_ENCODER_CAL: return "ENCODER_TEST";
    case MODE_RUN:         return "LINE_FOLLOW";
    case MODE_MANUAL:      return "MANUAL";
    default:               return "UNKNOWN";
  }
}

static const char *DirStr(int8_t d)
{
  if (d > 0) return "FORWARD";
  if (d < 0) return "REVERSE";
  return "STOP";
}

/* ---------------- JSON Emitters --------------------------------------- */
static void EmitHello(void)
{
  char b[160];
  snprintf(b, sizeof b,
           "{\"type\":\"hello\",\"version\":1,\"firmware\":\"line_followy_g474\",\"timestamp_ms\":%lu,\"ppr\":%d,\"wheel_mm\":%d}\r\n",
           (unsigned long)HAL_GetTick(), (int)PULSES_PER_REV, (int)WHEEL_DIAMETER_MM);
  Log(b);
}

static void EmitEvent(const char *ev, int step, const char *detail)
{
  char b[240];
  snprintf(b, sizeof b,
           "{\"type\":\"event\",\"version\":1,\"timestamp_ms\":%lu,\"event\":\"%s\",\"step\":%d,\"detail\":\"%s\",\"left_enc\":%lu,\"right_enc\":%lu}\r\n",
           (unsigned long)HAL_GetTick(), ev, step, detail,
           (unsigned long)encLeft, (unsigned long)encRight);
  Log(b);
}

static void EmitAck(const char *cmd, uint8_t ok, const char *detail)
{
  char b[220];
  snprintf(b, sizeof b,
           "{\"type\":\"ack\",\"version\":1,\"timestamp_ms\":%lu,\"cmd\":\"%s\",\"ok\":%s,\"detail\":\"%s\"}\r\n",
           (unsigned long)HAL_GetTick(), cmd, ok ? "true" : "false", detail);
  Log(b);
}

static void PrintParams(void)
{
  if (!telemEnabled) {
    char b[120];
    snprintf(b, sizeof b, "mode=%d run=%d Base=%d Kp(x10)=%d Kd(x10)=%d Min=%d\r\n",
             appMode, running, (int)baseSpeed, (int)lroundf(kp * 10.0f),
             (int)lroundf(kd * 10.0f), (int)motorMinPct);
    Log(b);
    return;
  }

  char fBase[12], fKp[12], fKd[12], fSearch[12], fRev[12], fMin[12], fMax[12];
  char fLTrim[12], fRTrim[12], fSharpThr[12], fSharpSpd[12], fObsCm[12];
  FmtFix1(fBase, sizeof fBase, baseSpeed);
  FmtFix2(fKp, sizeof fKp, kp);
  FmtFix2(fKd, sizeof fKd, kd);
  FmtFix1(fSearch, sizeof fSearch, searchSpeed);
  FmtFix1(fRev, sizeof fRev, reverseSpeed);
  FmtFix1(fMin, sizeof fMin, motorMinPct);
  FmtFix1(fMax, sizeof fMax, motorMaxPct);
  FmtFix2(fLTrim, sizeof fLTrim, leftTrim);
  FmtFix2(fRTrim, sizeof fRTrim, rightTrim);
  FmtFix2(fSharpThr, sizeof fSharpThr, sharpTurnThr);
  FmtFix1(fSharpSpd, sizeof fSharpSpd, sharpTurnSpd);
  FmtFix1(fObsCm, sizeof fObsCm, obstacleStopCm);

  char b[780];
  snprintf(b, sizeof b,
           "{\"type\":\"params\",\"version\":1,\"timestamp_ms\":%lu,\"mode\":%u,\"running\":%u,"
           "\"base_speed\":%s,\"kp\":%s,\"kd\":%s,\"search_speed\":%s,\"reverse_speed\":%s,"
           "\"motor_min_pct\":%s,\"motor_max_pct\":%s,\"stop_on_all_black\":%u,"
           "\"left_trim\":%s,\"right_trim\":%s,\"left_invert\":%u,\"right_invert\":%u,"
           "\"sharp_turn_threshold\":%s,\"sharp_turn_speed\":%s,"
           "\"turn_90_enabled\":%u,\"turn_90_timeout_ms\":%lu,\"junction_probe_ms\":%lu,"
           "\"obstacle_enabled\":%u,\"obstacle_stop_cm\":%s,\"obstacle_auto_resume\":%u,"
           "\"buzzer_mode\":%u,"
           "\"telem_enabled\":%u,\"telem_rate_hz\":%u,\"comms_timeout_ms\":%lu,"
           "\"pulses_per_rev\":%d,\"wheel_diameter_mm\":%d}\r\n",
           (unsigned long)HAL_GetTick(), (unsigned)appMode, (unsigned)running,
           fBase, fKp, fKd, fSearch, fRev, fMin, fMax, (unsigned)stopOnAllBlack,
           fLTrim, fRTrim, (unsigned)leftInvert, (unsigned)rightInvert,
           fSharpThr, fSharpSpd,
           (unsigned)turn90Enabled, (unsigned long)turn90MaxMs, (unsigned long)juncProbeMs,
           (unsigned)obstacleEnabled, fObsCm, (unsigned)obstacleAutoResume,
           (unsigned)buzzerMode,
           (unsigned)telemEnabled, (unsigned)telemRateHz, (unsigned long)commsTimeoutMs,
           (int)PULSES_PER_REV, (int)WHEEL_DIAMETER_MM);
  Log(b);
}

static void EmitTelemetry(void)
{
  char fErr[12], fPrev[12], fDelta[12], fKp[12], fKd[12];
  char fPTerm[12], fDTerm[12], fCorr[12], fBase[12];
  char fLReq[12], fRReq[12], fLPwm[12], fRPwm[12], fObs[12];

  FmtFix2(fErr, sizeof fErr, snap.error);
  FmtFix2(fPrev, sizeof fPrev, snap.previousError);
  FmtFix2(fDelta, sizeof fDelta, snap.deltaError);
  FmtFix2(fKp, sizeof fKp, kp);
  FmtFix2(fKd, sizeof fKd, kd);
  FmtFix2(fPTerm, sizeof fPTerm, snap.pTerm);
  FmtFix2(fDTerm, sizeof fDTerm, snap.dTerm);
  FmtFix2(fCorr, sizeof fCorr, snap.correction);
  FmtFix1(fBase, sizeof fBase, snap.effBaseSpeed);
  FmtFix1(fLReq, sizeof fLReq, snap.leftReq);
  FmtFix1(fRReq, sizeof fRReq, snap.rightReq);
  FmtFix1(fLPwm, sizeof fLPwm, snap.leftPwm);
  FmtFix1(fRPwm, sizeof fRPwm, snap.rightPwm);
  if (ultraValid) FmtFix1(fObs, sizeof fObs, obstacleDistCm);
  else            snprintf(fObs, sizeof fObs, "null");

  uint32_t eL = encLeft;
  uint32_t eR = encRight;

  char b[760];
  snprintf(b, sizeof b,
           "{\"type\":\"telemetry\",\"version\":1,\"sequence\":%lu,\"timestamp_ms\":%lu,"
           "\"mode\":\"%s\",\"running\":%u,\"arming\":%u,"
           "\"sensors\":[%u,%u,%u,%u,%u,%u,%u,%u],\"sensor_count\":%u,"
           "\"error\":%s,\"previous_error\":%s,\"delta_error\":%s,"
           "\"kp\":%s,\"kd\":%s,\"p_term\":%s,\"d_term\":%s,\"correction\":%s,\"base_speed\":%s,"
           "\"left_req\":%s,\"right_req\":%s,\"left_pwm\":%s,\"right_pwm\":%s,"
           "\"left_dir\":\"%s\",\"right_dir\":\"%s\","
           "\"left_enc\":%lu,\"right_enc\":%lu,\"sat_l\":%u,\"sat_r\":%u,"
           "\"obstacle_cm\":%s,\"obstacle_detected\":%u,\"ultra_ok\":%u,\"buzzer_active\":%u,\"robot_state\":\"%s\"}\r\n",
           (unsigned long)(++telemSeq), (unsigned long)HAL_GetTick(),
           ModeStr(appMode), (unsigned)running, (unsigned)snap.arming,
           snap.sensors[0], snap.sensors[1], snap.sensors[2], snap.sensors[3],
           snap.sensors[4], snap.sensors[5], snap.sensors[6], snap.sensors[7],
           (unsigned)snap.sensorCount,
           fErr, fPrev, fDelta, fKp, fKd, fPTerm, fDTerm, fCorr, fBase,
           fLReq, fRReq, fLPwm, fRPwm,
           DirStr(snap.leftDir), DirStr(snap.rightDir),
           (unsigned long)eL, (unsigned long)eR,
           (unsigned)snap.satL, (unsigned)snap.satR,
           fObs, (unsigned)obstacleDetected, (unsigned)ultraValid, (unsigned)buzzerActive, snap.robotState);
  LogRaw(b, 1);
}

/* ---------------- Motor driver (L298N) --------------------------------- */
/* pct -100..+100. useMin=1 maps 1..100 % onto motorMinPct..motorMaxPct  */
static void MotorDrive(uint8_t side, float pct, uint8_t useMin)
{
  float trimmed = pct * ((side == SIDE_LEFT) ? leftTrim : rightTrim);
  uint8_t saturated = (fabsf(trimmed) > motorMaxPct) ? 1U : 0U;
  if (trimmed >  motorMaxPct) trimmed =  motorMaxPct;
  if (trimmed < -motorMaxPct) trimmed = -motorMaxPct;

  float reqSigned = trimmed;
  float hwPct = ((side == SIDE_LEFT) ? leftInvert : rightInvert) ? -trimmed : trimmed;

  GPIO_TypeDef *pa, *pb; uint16_t na, nb;
  if (side == SIDE_LEFT) { pa = GPIOA; na = GPIO_PIN_6; pb = GPIOA; nb = GPIO_PIN_5; } /* IN1, IN2 */
  else                   { pa = GPIOA; na = GPIO_PIN_0; pb = GPIOA; nb = GPIO_PIN_1; } /* IN3, IN4 */

  float mag = fabsf(hwPct);
  uint32_t duty = 0;
  if (mag >= 1.0f) {
    if (useMin) {
      float span = motorMaxPct - motorMinPct;
      if (span < 0.0f) span = 0.0f;
      mag = motorMinPct + span * (mag / 100.0f);
    }
    if (mag > motorMaxPct) mag = motorMaxPct;
    duty = (uint32_t)(mag * (PWM_ARR + 1) / 100.0f);
    if (duty > PWM_ARR + 1) duty = PWM_ARR + 1;
  }

  int8_t dir = 0;
  if (duty == 0) {
    HAL_GPIO_WritePin(pa, na, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pb, nb, GPIO_PIN_RESET);
    reqSigned = 0.0f;
  } else if (hwPct > 0) {
    HAL_GPIO_WritePin(pa, na, GPIO_PIN_SET);
    HAL_GPIO_WritePin(pb, nb, GPIO_PIN_RESET);
    dir = (reqSigned >= 0.0f) ? 1 : -1;
  } else {
    HAL_GPIO_WritePin(pa, na, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pb, nb, GPIO_PIN_SET);
    dir = (reqSigned >= 0.0f) ? 1 : -1;
  }

  if (side == SIDE_LEFT) __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty);  /* ENA PA7  */
  else                   __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty);  /* ENB PB10 */

  float actualPct = (duty == 0) ? 0.0f : ((float)duty * 100.0f / (float)(PWM_ARR + 1));
  if (dir < 0) actualPct = -actualPct;

  if (side == SIDE_LEFT) {
    snap.leftReq  = reqSigned;
    snap.leftPwm  = actualPct;
    snap.leftDir  = dir;
    snap.satL     = saturated;
  } else {
    snap.rightReq = reqSigned;
    snap.rightPwm = actualPct;
    snap.rightDir = dir;
    snap.satR     = saturated;
  }
}
#define MotorSet(side, pct)  MotorDrive((side), (pct), 1)

static void MotorStopAll(void)
{
  MotorDrive(SIDE_LEFT, 0, 0);
  MotorDrive(SIDE_RIGHT, 0, 0);
}

/* ---------------- IR array --------------------------------------------- */
/* s[] = 1 where the line is seen, returns number of sensors on the line.
 * err = weighted position (-7..+7), 0 = centred.                          */
static uint8_t ReadLine(uint8_t *s, float *err)
{
  uint8_t cnt = 0; float sum = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    GPIO_PinState v = HAL_GPIO_ReadPin(irPins[i].port, irPins[i].pin);
    uint8_t on = BLACK_IS_HIGH ? (v == GPIO_PIN_SET) : (v == GPIO_PIN_RESET);
    s[i] = on;
    if (on) { cnt++; sum += irWeights[i]; }
  }
  *err = cnt ? (sum / cnt) : 0.0f;
  return cnt;
}

static void RefreshSensorSnapshotIdle(void)
{
  uint8_t s[NUM_SENSORS]; float err = 0.0f;
  uint8_t n = ReadLine(s, &err);
  memcpy(snap.sensors, s, NUM_SENSORS);
  snap.sensorCount = n;
  snap.error = err;
  snap.previousError = prevError;
  snap.deltaError = 0.0f;
  snap.pTerm = 0.0f;
  snap.dTerm = 0.0f;
  snap.correction = 0.0f;
  snap.effBaseSpeed = baseSpeed;
}

static void PrintIR(void)
{
  uint8_t s[NUM_SENSORS]; float err;
  uint8_t n = ReadLine(s, &err);
  memcpy(snap.sensors, s, NUM_SENSORS);
  snap.sensorCount = n;
  snap.error = err;
  if (!telemEnabled) {
    char b[80];
    snprintf(b, sizeof b, "IR %d %d %d %d %d %d %d %d | n=%d err(x10)=%d\r\n",
             s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], n, (int)lroundf(err * 10.0f));
    Log(b);
  } else {
    EmitTelemetry();
  }
}

static void PrintEnc(void)
{
  if (!telemEnabled) {
    const float mmPerPulse = 3.14159f * WHEEL_DIAMETER_MM / PULSES_PER_REV;
    char b[100];
    snprintf(b, sizeof b, "ENC L=%lu R=%lu | dist L=%d mm R=%d mm\r\n",
             (unsigned long)encLeft, (unsigned long)encRight,
             (int)(encLeft * mmPerPulse), (int)(encRight * mmPerPulse));
    Log(b);
  } else {
    EmitTelemetry();
  }
}

/* ---------------- Button (B1, PC13) ------------------------------------- */
static uint8_t ButtonPressed(void)
{
  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != btnIdle) {
    HAL_Delay(30);
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != btnIdle) {
      while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != btnIdle) {
        VcpPumpTx();
        HAL_Delay(10);
      }
      return 1;
    }
  }
  return 0;
}

/* ---------------- Encoder & Ultrasonic EXTI callbacks ----------------- */
static void EncPulse(uint16_t pin)
{
  uint32_t now = DWT->CYCCNT;
  if (pin == GPIO_PIN_9) {                     /* PB9 = left DO  */
    if ((now - encLastL) > ENC_MIN_GAP_CYC) { encLeft++;  encLastL = now; }
  } else if (pin == GPIO_PIN_8) {              /* PB8 = right DO */
    if ((now - encLastR) > ENC_MIN_GAP_CYC) { encRight++; encLastR = now; }
  } else if (pin == ECHO_PIN) {                /* PA4 (A2) = HC-SR04 ECHO */
    if (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET) {
      echoRiseCyc = now;
      echoWaitFall = 1;
    } else if (echoWaitFall) {
      uint32_t dtUs = (now - echoRiseCyc) / 170UL; /* 170 MHz SYSCLK */
      echoWaitFall = 0;
      if (dtUs >= 200UL && dtUs <= 25000UL) {
        echoLastUs = dtUs;
        echoLastMs = HAL_GetTick();
        echoUpdated = 1;
      }
    }
  }
}
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin) { EncPulse(GPIO_Pin); }
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)        { EncPulse(GPIO_Pin); }

/* Non-blocking 60 ms ping + obstacle debouncer (never stalls 5 ms PID loop) */
static void ServiceUltrasonic(void)
{
  static uint32_t lastPingMs = 0;
  uint32_t nowMs = HAL_GetTick();

  if (echoUpdated) {
    echoUpdated = 0;
    float cm = (float)echoLastUs * 0.01715f;
    obstacleDistCm = cm;
    ultraValid = 1;

    if (obstacleEnabled && cm <= obstacleStopCm) {
      obsClearCount = 0;
      if (obsHitCount < 250) obsHitCount++;
      if (!obstacleDetected && obsHitCount >= 3) {
        obstacleDetected = 1;
        EmitEvent("OBSTACLE", (int)lroundf(cm), "Obstacle detected within threshold");
      }
    } else {
      obsHitCount = 0;
      if (obsClearCount < 250) obsClearCount++;
      if (obstacleDetected && obsClearCount >= 3) {
        obstacleDetected = 0;
        EmitEvent("OBSTACLE_CLEAR", (int)lroundf(cm), "Obstacle path cleared");
      }
    }
  }

  /* If no valid echo arrived for 350 ms, mark sensor out-of-range/disconnected */
  if (ultraValid && (nowMs - echoLastMs) > 350UL) {
    ultraValid = 0;
    obsHitCount = 0;
    obsClearCount = 0;
    if (obstacleDetected) {
      obstacleDetected = 0;
      EmitEvent("OBSTACLE_CLEAR", 0, "Ultrasonic timeout — obstacle cleared");
    }
  }

  if ((nowMs - lastPingMs) >= 60UL) {
    lastPingMs = nowMs;
    echoWaitFall = 0;
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
    uint32_t startCyc = DWT->CYCCNT;
    while ((DWT->CYCCNT - startCyc) < 1870UL) { } /* ~11 us trigger pulse at 170 MHz */
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
  }
}

/* ---------------- Non-blocking Buzzer Init & Service (PC1 / A4) ------- */
static void BuzzerSetOutput(uint8_t outMode)
{
  if (outMode == buzzerPinState) return;
  buzzerPinState = outMode;

  GPIO_InitTypeDef g = {0};
  g.Pin = BUZZER_PIN;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  if (outMode == 2U) {
    /* 2.4 kHz 50% square wave on TIM1_CH2 (AF2 on PC1) for passive piezo */
    g.Mode = GPIO_MODE_AF_PP;
    g.Alternate = GPIO_AF2_TIM1;
    HAL_GPIO_Init(BUZZER_PORT, &g);
    __HAL_TIM_SET_COMPARE(&htim1Buz, TIM_CHANNEL_2, 208U);
  } else {
    __HAL_TIM_SET_COMPARE(&htim1Buz, TIM_CHANNEL_2, 0U);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Alternate = 0;
    HAL_GPIO_Init(BUZZER_PORT, &g);
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN,
                      (outMode == 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

static void BuzzerInit(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  TIM_OC_InitTypeDef oc = {0};
  htim1Buz.Instance = TIM1;
  htim1Buz.Init.Prescaler = 169U;              /* 170 MHz / 170 = 1 MHz tick   */
  htim1Buz.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1Buz.Init.Period = 415U;                 /* 1 MHz / 416 = 2404 Hz tone   */
  htim1Buz.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1Buz.Init.RepetitionCounter = 0;
  htim1Buz.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim1Buz);

  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim1Buz, &oc, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1Buz, TIM_CHANNEL_2);
  TIM1->BDTR |= TIM_BDTR_MOE;

  GPIO_InitTypeDef g = {0};
  g.Pin = BUZZER_PIN;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(BUZZER_PORT, &g);
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
  buzzerPinState = 0;
  buzzerActive = 0;
}

static void ServiceBuzzer(void)
{
  uint32_t nowMs = HAL_GetTick();
  if (buzzerTestReq && (int32_t)(nowMs - buzzerTestUntilMs) >= 0) {
    buzzerTestReq = 0;
  }

  uint8_t alert = (buzzerMode != 0U) && ((obstacleEnabled && obstacleDetected) || buzzerTestReq);
  if (!alert) {
    BuzzerSetOutput(0U);
    buzzerActive = 0;
    buzzerPhaseStartMs = 0;
    return;
  }

  if (buzzerPhaseStartMs == 0) {
    buzzerPhaseStartMs = nowMs;
  }
  uint32_t phase = (nowMs - buzzerPhaseStartMs) % 480UL;

  if (buzzerMode == 1U) {
    /* Active KY-012 DC buzzer */
    if (phase < 220UL) { BuzzerSetOutput(1U); buzzerActive = 1; }
    else               { BuzzerSetOutput(0U); buzzerActive = 0; }
  } else if (buzzerMode == 2U) {
    /* Passive KY-006 2.4 kHz tone buzzer */
    if (phase < 220UL) { BuzzerSetOutput(2U); buzzerActive = 1; }
    else               { BuzzerSetOutput(0U); buzzerActive = 0; }
  } else {
    /* Dual Auto: fires Active DC then Passive 2.4 kHz so either module beeps */
    if      (phase < 150UL) { BuzzerSetOutput(1U); buzzerActive = 1; }
    else if (phase < 300UL) { BuzzerSetOutput(2U); buzzerActive = 1; }
    else                    { BuzzerSetOutput(0U); buzzerActive = 0; }
  }
}

/* ---------------- Parameters Reset & Structured Commands ---------------- */
static void ResetParametersToDefaults(void)
{
  kp = DEFAULT_KP;
  kd = DEFAULT_KD;
  baseSpeed = DEFAULT_BASE_SPEED;
  searchSpeed = DEFAULT_SEARCH_SPEED;
  reverseSpeed = DEFAULT_REVERSE_SPEED;
  motorMinPct = DEFAULT_MOTOR_MIN_PCT;
  motorMaxPct = DEFAULT_MOTOR_MAX_PCT;
  leftTrim = DEFAULT_LEFT_TRIM;
  rightTrim = DEFAULT_RIGHT_TRIM;
  leftInvert = LEFT_INVERT;
  rightInvert = RIGHT_INVERT;
  sharpTurnThr = DEFAULT_SHARP_THR;
  sharpTurnSpd = DEFAULT_SHARP_SPD;
  turn90Enabled = DEFAULT_TURN90_ENABLED;
  turn90MaxMs = DEFAULT_TURN90_MAX_MS;
  juncProbeMs = DEFAULT_JUNC_PROBE_MS;
  turn90Dir = 0;
  juncDir = 0;
  obstacleEnabled = DEFAULT_OBS_ENABLED;
  obstacleStopCm = DEFAULT_OBS_STOP_CM;
  obstacleAutoResume = DEFAULT_OBS_AUTO_RES;
  buzzerMode = DEFAULT_BUZZER_MODE;
  stopOnAllBlack = DEFAULT_STOP_ALL_BLACK;
  telemEnabled = DEFAULT_TELEM_ENABLED;
  telemRateHz = DEFAULT_TELEM_HZ;
  commsTimeoutMs = DEFAULT_WDOG_MS;
}

static uint8_t ApplyKeyValue(const char *key, const char *valStr)
{
  float v = 0.0f;
  if (!ParseFloatStr(valStr, &v)) return 0;

  if (strcmp(key, "kp") == 0) {
    kp = ClampF(v, 0.0f, 50.0f);
  } else if (strcmp(key, "kd") == 0) {
    kd = ClampF(v, 0.0f, 100.0f);
  } else if (strcmp(key, "base") == 0 || strcmp(key, "base_speed") == 0) {
    baseSpeed = ClampF(v, 0.0f, 100.0f);
  } else if (strcmp(key, "search") == 0 || strcmp(key, "search_speed") == 0) {
    searchSpeed = ClampF(v, 0.0f, 100.0f);
  } else if (strcmp(key, "rev_spd") == 0 || strcmp(key, "reverse_speed") == 0) {
    reverseSpeed = ClampF(v, 0.0f, 100.0f);
  } else if (strcmp(key, "min_pwm") == 0 || strcmp(key, "motor_min_pct") == 0) {
    float hi = (motorMaxPct > 5.0f) ? (motorMaxPct - 1.0f) : 0.0f;
    if (hi > 95.0f) hi = 95.0f;
    motorMinPct = ClampF(v, 0.0f, hi);
  } else if (strcmp(key, "max_pwm") == 0 || strcmp(key, "motor_max_pct") == 0) {
    float lo = (motorMinPct + 1.0f > 10.0f) ? (motorMinPct + 1.0f) : 10.0f;
    motorMaxPct = ClampF(v, lo, 100.0f);
  } else if (strcmp(key, "all_black") == 0 || strcmp(key, "stop_on_all_black") == 0) {
    stopOnAllBlack = (v >= 0.5f) ? 1U : 0U;
  } else if (strcmp(key, "l_trim") == 0 || strcmp(key, "left_trim") == 0) {
    leftTrim = ClampF(v, 0.50f, 1.50f);
  } else if (strcmp(key, "r_trim") == 0 || strcmp(key, "right_trim") == 0) {
    rightTrim = ClampF(v, 0.50f, 1.50f);
  } else if (strcmp(key, "l_inv") == 0 || strcmp(key, "left_invert") == 0) {
    leftInvert = (v >= 0.5f) ? 1U : 0U;
  } else if (strcmp(key, "r_inv") == 0 || strcmp(key, "right_invert") == 0) {
    rightInvert = (v >= 0.5f) ? 1U : 0U;
  } else if (strcmp(key, "sharp_thr") == 0 || strcmp(key, "sharp_turn_threshold") == 0) {
    sharpTurnThr = ClampF(v, 1.0f, 7.0f);
  } else if (strcmp(key, "sharp_spd") == 0 || strcmp(key, "sharp_turn_speed") == 0) {
    sharpTurnSpd = ClampF(v, 0.0f, 100.0f);
  } else if (strcmp(key, "turn90") == 0 || strcmp(key, "turn_90_enabled") == 0) {
    turn90Enabled = (v >= 0.5f) ? 1U : 0U;
    if (!turn90Enabled) turn90Dir = 0;
  } else if (strcmp(key, "turn90_ms") == 0 || strcmp(key, "turn_90_timeout_ms") == 0) {
    turn90MaxMs = (uint32_t)lroundf(ClampF(v, 150.0f, 2000.0f));
  } else if (strcmp(key, "junc_ms") == 0 || strcmp(key, "junction_probe_ms") == 0) {
    juncProbeMs = (uint32_t)lroundf(ClampF(v, 40.0f, 350.0f));
  } else if (strcmp(key, "obs_en") == 0 || strcmp(key, "obstacle_enabled") == 0) {
    obstacleEnabled = (v >= 0.5f) ? 1U : 0U;
    if (!obstacleEnabled) { obstacleDetected = 0; obsPausedRun = 0; }
  } else if (strcmp(key, "obs_cm") == 0 || strcmp(key, "obstacle_stop_cm") == 0) {
    obstacleStopCm = ClampF(v, 5.0f, 150.0f);
  } else if (strcmp(key, "obs_res") == 0 || strcmp(key, "obstacle_auto_resume") == 0) {
    obstacleAutoResume = (v >= 0.5f) ? 1U : 0U;
  } else if (strcmp(key, "buz_mode") == 0 || strcmp(key, "buzzer_mode") == 0) {
    buzzerMode = (uint8_t)lroundf(ClampF(v, 0.0f, 3.0f));
    if (buzzerMode == 0U) {
      buzzerTestReq = 0;
      BuzzerSetOutput(0U);
      buzzerActive = 0;
    }
  } else if (strcmp(key, "rate") == 0 || strcmp(key, "telem_rate_hz") == 0) {
    telemRateHz = (uint8_t)lroundf(ClampF(v, 1.0f, 25.0f));
  } else if (strcmp(key, "telem") == 0 || strcmp(key, "telem_enabled") == 0) {
    telemEnabled = (v >= 0.5f) ? 1U : 0U;
  } else if (strcmp(key, "wdog") == 0 || strcmp(key, "comms_timeout_ms") == 0) {
    commsTimeoutMs = (uint32_t)lroundf(ClampF(v, 0.0f, 10000.0f));
  } else {
    return 0;
  }
  return 1;
}

static void HandleLineCommand(char *line)
{
  if (line[0] == ':') line++;
  while (*line == ' ' || *line == '\t') line++;

  if (strncmp(line, "SET ", 4) == 0 || strncmp(line, "set ", 4) == 0) {
    char *p = line + 4;
    uint8_t okCount = 0, failCount = 0;
    char *savePtr = NULL;
    char *tok = strtok_r(p, ",", &savePtr);
    while (tok != NULL) {
      while (*tok == ' ' || *tok == '\t') tok++;
      char *eq = strchr(tok, '=');
      if (eq != NULL) {
        *eq = '\0';
        char *key = tok;
        char *val = eq + 1;
        /* trim trailing space on key */
        size_t klen = strlen(key);
        while (klen > 0 && (key[klen - 1] == ' ' || key[klen - 1] == '\t')) {
          key[--klen] = '\0';
        }
        if (ApplyKeyValue(key, val)) okCount++;
        else failCount++;
      } else {
        failCount++;
      }
      tok = strtok_r(NULL, ",", &savePtr);
    }
    if (okCount > 0 && failCount == 0) {
      EmitAck("set", 1, "updated");
    } else {
      EmitAck("set", 0, "invalid_key_or_value");
    }
    PrintParams();
  } else if (strncmp(line, "TELEM ", 6) == 0) {
    float v = 1.0f;
    if (ParseFloatStr(line + 6, &v)) {
      telemEnabled = (v >= 0.5f) ? 1U : 0U;
      EmitAck("telem", 1, telemEnabled ? "on" : "off");
      PrintParams();
    } else {
      EmitAck("telem", 0, "invalid");
    }
  } else if (strncmp(line, "RATE ", 5) == 0) {
    float v = (float)DEFAULT_TELEM_HZ;
    if (ParseFloatStr(line + 5, &v)) {
      telemRateHz = (uint8_t)lroundf(ClampF(v, 1.0f, 25.0f));
      EmitAck("rate", 1, "updated");
      PrintParams();
    } else {
      EmitAck("rate", 0, "invalid");
    }
  } else if (strcmp(line, "RESET") == 0) {
    ResetParametersToDefaults();
    EmitAck("reset", 1, "defaults_restored");
    PrintParams();
  } else if (strncmp(line, "DRIVE ", 6) == 0 || strncmp(line, "drive ", 6) == 0) {
    char *p = line + 6;
    char *comma = strchr(p, ',');
    float lVal = 0.0f, rVal = 0.0f;
    if (comma != NULL) {
      *comma = '\0';
      if (ParseFloatStr(p, &lVal) && ParseFloatStr(comma + 1, &rVal)) {
        appMode = MODE_MANUAL;
        running = 1;
        manualLeftPct = ClampF(lVal, -100.0f, 100.0f);
        manualRightPct = ClampF(rVal, -100.0f, 100.0f);
        EmitAck("drive", 1, "manual_drive");
        EmitEvent("MANUAL_DRIVE", 0, "Manual drive command applied");
        PrintParams();
        return;
      }
    }
    EmitAck("drive", 0, "invalid_drive_args");
  } else if (strcmp(line, "PARAMS") == 0) {
    EmitHello();
    PrintParams();
    EmitAck("params", 1, "sent");
  } else if (strcmp(line, "PING") == 0) {
    EmitAck("ping", 1, "pong");
  } else if (strcmp(line, "BEEP") == 0 || strcmp(line, "beep") == 0) {
    if (buzzerMode == 0U) buzzerMode = DEFAULT_BUZZER_MODE;
    buzzerTestUntilMs = HAL_GetTick() + 450UL;
    buzzerTestReq = 1;
    buzzerPhaseStartMs = HAL_GetTick();
    EmitAck("beep", 1, "buzzing");
  } else {
    EmitAck("cmd", 0, "unknown_line_cmd");
  }
}

/* ---------------- Single-char + mixed command processor --------------- */
static void HandleSingleChar(uint8_t c)
{
  switch (c) {
    case 'g':
      if (appMode == MODE_MANUAL) {
        appMode = MODE_RUN;
      }
      running = 1;
      EmitAck("go", 1, ModeStr(appMode));
      break;
    case 'r':
      appMode = MODE_MANUAL;
      running = 1;
      manualLeftPct = -reverseSpeed;
      manualRightPct = -reverseSpeed;
      snap.arming = 0;
      snap.robotState = "REVERSING";
      EmitAck("reverse", 1, "reversing");
      EmitEvent("REVERSE", 0, "Manual reverse started");
      break;
    case 'f':
      appMode = MODE_MANUAL;
      running = 1;
      manualLeftPct = baseSpeed;
      manualRightPct = baseSpeed;
      snap.arming = 0;
      snap.robotState = "MANUAL_FORWARD";
      EmitAck("forward", 1, "manual_forward");
      EmitEvent("MANUAL_FORWARD", 0, "Manual forward started");
      break;
    case 'x':
    case 0x18:
      running = 0;
      motorTestAbort = 1;
      MotorStopAll();
      snap.arming = 0;
      snap.robotState = "STOPPED";
      EmitAck("stop", 1, "motors_stopped");
      EmitEvent("STOP", 0, "Stop command received");
      break;
    case '0': case '1': case '2': case '3':
      appMode = (uint8_t)(c - '0');
      running = 0;
      motorTestAbort = 1;
      MotorStopAll();
      snap.arming = 0;
      snap.robotState = (appMode == MODE_RUN) ? "IDLE" : ModeStr(appMode);
      EmitAck("mode", 1, ModeStr(appMode));
      EmitEvent("MODE_CHANGE", (int)appMode, ModeStr(appMode));
      break;
    case '+': baseSpeed = ClampF(baseSpeed + 5.0f, 0.0f, 100.0f); EmitAck("+", 1, "base_up"); break;
    case '-': baseSpeed = ClampF(baseSpeed - 5.0f, 0.0f, 100.0f); EmitAck("-", 1, "base_down"); break;
    case 'q': kp = ClampF(kp + 0.5f, 0.0f, 50.0f); EmitAck("q", 1, "kp_up"); break;
    case 'a': kp = ClampF(kp - 0.5f, 0.0f, 50.0f); EmitAck("a", 1, "kp_down"); break;
    case 'w': kd = ClampF(kd + 1.0f, 0.0f, 100.0f); EmitAck("w", 1, "kd_up"); break;
    case 's': kd = ClampF(kd - 1.0f, 0.0f, 100.0f); EmitAck("s", 1, "kd_down"); break;
    case 'c':
      encLeft = 0; encRight = 0;
      EmitAck("clear_enc", 1, "zeroed");
      EmitEvent("ENC_RESET", 0, "Encoder counts cleared");
      break;
    case 'e': PrintEnc(); return;
    case 'i': PrintIR();  return;
    case '?': EmitHello(); PrintParams(); return;
    default:
      return;
  }
  PrintParams();
}

static void ProcessRxCommands(void)
{
  PollVcpRx();

  if (cmdLineMode && (HAL_GetTick() - cmdLineStartMs > CMD_LINE_TIMEOUT)) {
    cmdLineMode = 0;
    cmdLineLen = 0;
  }

  uint8_t b = 0;
  while (RxPop(&b)) {
    lastCommsRxMs = HAL_GetTick();

    /* Immediate unbuffered emergency stop byte */
    if (b == 0x18 || b == '!') {
      cmdLineMode = 0;
      cmdLineLen = 0;
      HandleSingleChar('x');
      continue;
    }

    if (cmdLineMode) {
      if (b == '\r' || b == '\n') {
        cmdLine[cmdLineLen] = '\0';
        cmdLineMode = 0;
        cmdLineLen = 0;
        if (cmdLine[0] != '\0') {
          HandleLineCommand(cmdLine);
        }
      } else if (cmdLineLen < (CMD_LINE_MAX - 1U)) {
        cmdLine[cmdLineLen++] = (char)b;
      } else {
        cmdLineMode = 0;
        cmdLineLen = 0;
        EmitAck("cmd", 0, "line_overflow");
      }
    } else {
      if (b == '\r' || b == '\n' || b == ' ' || b == '\t') {
        continue;
      }
      if (b == ':') {
        cmdLineMode = 1;
        cmdLineLen = 0;
        cmdLineStartMs = HAL_GetTick();
        cmdLine[cmdLineLen++] = (char)b;
      } else {
        HandleSingleChar(b);
      }
    }
  }
}

/* ---------------- Periodic telemetry scheduler ------------------------ */
static void ServiceTelemetry(uint8_t refreshIdleSensors)
{
  static uint32_t lastTelemMs = 0;
  if (!telemEnabled) return;
  uint32_t periodMs = 1000UL / (uint32_t)(telemRateHz ? telemRateHz : 1U);
  uint32_t now = HAL_GetTick();
  if ((now - lastTelemMs) < periodMs) return;
  lastTelemMs = now;

  if (refreshIdleSensors) {
    RefreshSensorSnapshotIdle();
  }
  EmitTelemetry();
}

/* ---------------- MODE 0: sensor test ----------------------------------- */
static void ModeSensorTest(void)
{
  static uint32_t t = 0;
  MotorStopAll();
  snap.arming = 0;
  snap.robotState = "SENSOR_TEST";

  uint8_t s[NUM_SENSORS]; float err = 0.0f;
  uint8_t n = ReadLine(s, &err);
  memcpy(snap.sensors, s, NUM_SENSORS);
  snap.sensorCount = n;
  snap.error = err;
  snap.previousError = prevError;
  snap.deltaError = 0.0f;
  snap.pTerm = 0.0f;
  snap.dTerm = 0.0f;
  snap.correction = 0.0f;
  snap.effBaseSpeed = baseSpeed;

  if (!telemEnabled) {
    if (HAL_GetTick() - t < 200) return;
    t = HAL_GetTick();
    PrintIR();
  }
}

/* ---------------- MODE 1: motor test (WHEELS RAISED) --------------------- */
static uint8_t MotorTestWait(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < ms) {
    ProcessRxCommands();
    VcpPumpTx();
    ServiceTelemetry(1);
    if (motorTestAbort || appMode != MODE_MOTOR_TEST) {
      MotorStopAll();
      return 0;
    }
    HAL_Delay(2);
  }
  return 1;
}

static void ModeMotorTest(void)
{
  static uint8_t step = 0;
  snap.arming = 0;
  snap.robotState = "MOTOR_TEST";

  uint8_t go = 0;
  if (ButtonPressed()) go = 1;
  if (running) { running = 0; go = 1; }
  if (!go) return;

  motorTestAbort = 0;
  encLeft = 0; encRight = 0;
  uint8_t completed = 1;

  switch (step) {
    case 0:
      EmitEvent("MOTOR_TEST", 0, "T0: LEFT forward");
      MotorDrive(SIDE_LEFT, MOTOR_TEST_PCT, 0);
      completed = MotorTestWait(2000);
      break;
    case 1:
      EmitEvent("MOTOR_TEST", 1, "T1: RIGHT forward");
      MotorDrive(SIDE_RIGHT, MOTOR_TEST_PCT, 0);
      completed = MotorTestWait(2000);
      break;
    case 2:
      EmitEvent("MOTOR_TEST", 2, "T2: BOTH forward");
      MotorDrive(SIDE_LEFT, MOTOR_TEST_PCT, 0);
      MotorDrive(SIDE_RIGHT, MOTOR_TEST_PCT, 0);
      completed = MotorTestWait(3000);
      break;
    case 3:
      EmitEvent("MOTOR_TEST", 3, "T3: BOTH reverse");
      MotorDrive(SIDE_LEFT, -MOTOR_TEST_PCT, 0);
      MotorDrive(SIDE_RIGHT, -MOTOR_TEST_PCT, 0);
      completed = MotorTestWait(2000);
      break;
    case 4:
      EmitEvent("MOTOR_TEST", 4, "T4: RAMP 5..100%");
      for (int p = 5; p <= 100; p += 5) {
        MotorDrive(SIDE_LEFT, (float)p, 0);
        MotorDrive(SIDE_RIGHT, (float)p, 0);
        encLeft = 0; encRight = 0;
        if (!MotorTestWait(600)) { completed = 0; break; }
        if (!telemEnabled) {
          char b[64];
          snprintf(b, sizeof b, "duty=%d%% L=%lu R=%lu\r\n", p,
                   (unsigned long)encLeft, (unsigned long)encRight);
          Log(b);
        } else {
          char detail[48];
          snprintf(detail, sizeof detail, "ramp duty=%d%%", p);
          EmitEvent("MOTOR_RAMP", p, detail);
        }
      }
      break;
  }

  MotorStopAll();
  if (completed) {
    char detail[64];
    snprintf(detail, sizeof detail, "done step %d L=%lu R=%lu",
             step, (unsigned long)encLeft, (unsigned long)encRight);
    EmitEvent("MOTOR_TEST_DONE", step, detail);
    step = (uint8_t)((step + 1U) % 5U);
  } else {
    EmitEvent("MOTOR_TEST_ABORT", step, "Aborted by stop or mode change");
  }
}

/* ---------------- MODE 2: encoder test ----------------------------------- */
static void ModeEncoderCal(void)
{
  static uint32_t t = 0;
  MotorStopAll();
  snap.arming = 0;
  snap.robotState = "ENCODER_TEST";

  if (ButtonPressed()) {
    encLeft = 0; encRight = 0;
    EmitEvent("ENC_RESET", 0, "Zeroed via B1 button");
  }
  if (!telemEnabled) {
    if (HAL_GetTick() - t < 500) return;
    t = HAL_GetTick();
    PrintEnc();
  }
}

/* ---------------- MODE 3: line following --------------------------------- */
static void ModeRun(void)
{
  static uint32_t t = 0, startAt = 0;
  static uint8_t was = 0;

  if (ButtonPressed()) {
    running = !running;
    EmitEvent(running ? "START" : "STOP", 0, "Toggled via B1 button");
    PrintParams();
  }

  if (running && !was) {                       /* just started: wait 1 s */
    prevError = 0; lastError = 0;
    turn90Dir = 0;
    turn90SawClear = 0;
    juncDir = 0;
    juncIgnoreUntilMs = 0;
    startAt = HAL_GetTick() + 1000UL;
    EmitEvent("ARMING", 0, "1s pre-start arming delay");
  }
  was = running;

  if (!running) {
    turn90Dir = 0;
    turn90SawClear = 0;
    juncDir = 0;
    obsPausedRun = 0;
    MotorStopAll();
    snap.arming = 0;
    if (strcmp(snap.robotState, "STOPPED") != 0 &&
        strcmp(snap.robotState, "COMMS_TIMEOUT") != 0 &&
        strcmp(snap.robotState, "STOPPED_ALL_BLACK") != 0 &&
        strcmp(snap.robotState, "OBSTACLE_DETECTED") != 0) {
      snap.robotState = "IDLE";
    }
    return;
  }

  if (obstacleEnabled && obstacleDetected) {
    MotorStopAll();
    RefreshSensorSnapshotIdle();
    snap.arming = 0;
    snap.robotState = "OBSTACLE_DETECTED";
    if (!obstacleAutoResume) {
      running = 0;
      PrintParams();
    } else {
      obsPausedRun = 1;
    }
    return;
  }
  if (obsPausedRun) {
    obsPausedRun = 0;
    prevError = 0.0f;
  }

  if ((int32_t)(HAL_GetTick() - startAt) < 0) {
    MotorStopAll();
    snap.arming = 1;
    snap.robotState = "ARMING";
    RefreshSensorSnapshotIdle();
    return;
  }
  snap.arming = 0;

  if (HAL_GetTick() - t < LOOP_MS) return;
  t = HAL_GetTick();

  uint8_t s[NUM_SENSORS]; float err = 0.0f;
  uint8_t n = ReadLine(s, &err);
  memcpy(snap.sensors, s, NUM_SENSORS);
  snap.sensorCount = n;

  /* ---- 1. Active 90-degree sharp corner pivot (when no straight path exists) ---- */
  if (turn90Dir != 0) {
    uint32_t elapsed = HAL_GetTick() - turn90StartMs;
    if (!s[3] && !s[4]) {
      turn90SawClear = 1;
    }
    uint8_t centeredOnNewLeg = ((s[3] || s[4]) && s[0] == 0 && s[1] == 0 && s[6] == 0 && s[7] == 0) ? 1U : 0U;
    if ((elapsed >= DEFAULT_TURN90_MIN_MS && (turn90SawClear || elapsed >= 350UL) && centeredOnNewLeg) || (elapsed >= turn90MaxMs)) {
      lastError = (turn90Dir < 0) ? -7.0f : 7.0f;
      prevError = centeredOnNewLeg ? err : 0.0f;
      turn90Dir = 0;
      turn90SawClear = 0;
      juncIgnoreUntilMs = HAL_GetTick() + 550UL; /* let PD settle; prevent L->R ping-pong */
      EmitEvent("SHARP_90_DONE", centeredOnNewLeg ? 1 : 0,
                centeredOnNewLeg ? "90-deg turn aligned to line" : "90-deg turn timeout");
    } else {
      float piv = (sharpTurnSpd > 0.0f) ? sharpTurnSpd : DEFAULT_SHARP_SPD;
      snap.error = err;
      snap.previousError = prevError;
      snap.deltaError = 0.0f;
      snap.pTerm = 0.0f;
      snap.dTerm = 0.0f;
      snap.correction = 0.0f;
      snap.effBaseSpeed = piv;
      if (turn90Dir < 0) {
        snap.robotState = "SHARP_TURN_90_L";
        MotorSet(SIDE_LEFT, -piv);
        MotorSet(SIDE_RIGHT, piv);
      } else {
        snap.robotState = "SHARP_TURN_90_R";
        MotorSet(SIDE_LEFT, piv);
        MotorSet(SIDE_RIGHT, -piv);
      }
      return;
    }
  }

  /* ---- 2. Grid / Junction Forward Probe (Straight priority when 2+ paths) ---- */
  if (juncDir != 0) {
    uint32_t elapsed = HAL_GetTick() - juncStartMs;
    uint32_t minCrossMs = (juncProbeMs > 80UL) ? (juncProbeMs / 2UL) : 40UL;
    uint8_t straightClear = (s[0] == 0 && s[7] == 0 && (s[2] || s[3] || s[4] || s[5])) ? 1U : 0U;
    uint8_t probeTimedOut = (elapsed >= juncProbeMs) ? 1U : 0U;

    if (elapsed >= minCrossMs && straightClear) {
      /* Straight path confirmed after crossing perpendicular bar -> keep going straight! */
      juncDir = 0;
      juncIgnoreUntilMs = HAL_GetTick() + 250UL;
      prevError = err;
      lastError = err;
      EmitEvent("GRID_STRAIGHT", 1, "Straight + side junction: going straight");
    } else if (n == 0 || probeTimedOut) {
      /* No straight path ahead after crossing bar -> single 90-degree path only! */
      turn90Dir = juncDir;
      juncDir = 0;
      turn90StartMs = HAL_GetTick();
      turn90SawClear = (n == 0) ? 1U : 0U;
      lastError = (turn90Dir < 0) ? -7.0f : 7.0f;
      EmitEvent("SHARP_90_TURN", turn90Dir,
                (turn90Dir < 0) ? "Single 90-deg LEFT path detected" : "Single 90-deg RIGHT path detected");
      float piv = (sharpTurnSpd > 0.0f) ? sharpTurnSpd : DEFAULT_SHARP_SPD;
      snap.error = err;
      snap.effBaseSpeed = piv;
      snap.robotState = (turn90Dir < 0) ? "SHARP_TURN_90_L" : "SHARP_TURN_90_R";
      MotorSet(SIDE_LEFT,  (turn90Dir < 0) ? -piv :  piv);
      MotorSet(SIDE_RIGHT, (turn90Dir < 0) ?  piv : -piv);
      return;
    } else {
      /* Drive straight across perpendicular tape bar without letting side tape yank PD */
      float probeSpd = (baseSpeed < 60.0f) ? baseSpeed : 60.0f;
      snap.error = err;
      snap.previousError = prevError;
      snap.deltaError = 0.0f;
      snap.pTerm = 0.0f;
      snap.dTerm = 0.0f;
      snap.correction = 0.0f;
      snap.effBaseSpeed = probeSpd;
      snap.robotState = "JUNCTION_PROBE";
      MotorSet(SIDE_LEFT, probeSpd);
      MotorSet(SIDE_RIGHT, probeSpd);
      return;
    }
  }

  /* ---- 3. Detect Grid T-Junction vs Single 90-deg Corner Entry ---- */
  /* Require 4 contiguous edge sensors (S1..S4 or S5..S8) so normal angled crossing doesn't trigger */
  if (turn90Enabled && n >= 4 && n < NUM_SENSORS && (int32_t)(HAL_GetTick() - juncIgnoreUntilMs) >= 0) {
    uint8_t leftBar  = (s[0] == 1 && s[1] == 1 && s[2] == 1 && s[3] == 1 && s[7] == 0) ? 1U : 0U;
    uint8_t rightBar = (s[7] == 1 && s[6] == 1 && s[5] == 1 && s[4] == 1 && s[0] == 0) ? 1U : 0U;

    if (leftBar ^ rightBar) {
      juncDir = leftBar ? -1 : 1;
      juncStartMs = HAL_GetTick();
      float probeSpd = (baseSpeed < 55.0f) ? baseSpeed : 55.0f;
      snap.error = err;
      snap.effBaseSpeed = probeSpd;
      snap.robotState = "JUNCTION_PROBE";
      MotorSet(SIDE_LEFT, probeSpd);
      MotorSet(SIDE_RIGHT, probeSpd);
      return;
    }
  }

  if (n == 0) {                                /* line lost: spin toward last side */
    snap.error = lastError;
    snap.previousError = prevError;
    snap.deltaError = 0.0f;
    snap.pTerm = 0.0f;
    snap.dTerm = 0.0f;
    snap.correction = 0.0f;
    snap.effBaseSpeed = searchSpeed;
    snap.robotState = "LINE_LOST";
    if (lastError < 0.0f) { MotorSet(SIDE_LEFT, -searchSpeed); MotorSet(SIDE_RIGHT,  searchSpeed); }
    else                  { MotorSet(SIDE_LEFT,  searchSpeed); MotorSet(SIDE_RIGHT, -searchSpeed); }
    return;
  }

  if (stopOnAllBlack && n == NUM_SENSORS) {
    running = 0;
    MotorStopAll();
    snap.error = err;
    snap.previousError = prevError;
    snap.deltaError = 0.0f;
    snap.pTerm = 0.0f;
    snap.dTerm = 0.0f;
    snap.correction = 0.0f;
    snap.robotState = "STOPPED_ALL_BLACK";
    EmitEvent("ALL_BLACK_STOP", n, "Stopped on all-black line");
    PrintParams();
    return;
  }

  float deltaErr = err - prevError;
  float pTerm = kp * err;
  float dTerm = kd * deltaErr;
  float corr = pTerm + dTerm;                  /* PD controller (unscaled by dt) */
  float effBase = baseSpeed;
  if (sharpTurnSpd > 0.0f && fabsf(err) >= sharpTurnThr) {
    effBase = sharpTurnSpd;
  }

  snap.error = err;
  snap.previousError = prevError;
  snap.deltaError = deltaErr;
  snap.pTerm = pTerm;
  snap.dTerm = dTerm;
  snap.correction = corr;
  snap.effBaseSpeed = effBase;

  lastError = err;
  prevError = err;

  if (n == NUM_SENSORS) {
    snap.robotState = "INTERSECTION";
  } else if (fabsf(err) >= sharpTurnThr) {
    snap.robotState = "SHARP_TURN";
  } else if (err < -1.0f) {
    snap.robotState = "TURNING_LEFT";
  } else if (err > 1.0f) {
    snap.robotState = "TURNING_RIGHT";
  } else {
    snap.robotState = "LINE_FOLLOWING";
  }

  /* err > 0 : line on the right -> turn right -> left wheel faster */
  MotorSet(SIDE_LEFT,  effBase + corr);
  MotorSet(SIDE_RIGHT, effBase - corr);
}

/* ---------------- MODE 4: manual forward/reverse drive ---------------- */
static void ModeManual(void)
{
  static uint32_t t = 0;

  if (ButtonPressed()) {
    running = 0;
    MotorStopAll();
    snap.robotState = "STOPPED";
    EmitEvent("STOP", 0, "Manual drive stopped via B1");
    PrintParams();
    return;
  }

  if (!running) {
    MotorStopAll();
    RefreshSensorSnapshotIdle();
    if (strcmp(snap.robotState, "STOPPED") != 0 &&
        strcmp(snap.robotState, "COMMS_TIMEOUT") != 0) {
      snap.robotState = "IDLE";
    }
    return;
  }

  if (HAL_GetTick() - t < LOOP_MS) return;
  t = HAL_GetTick();

  RefreshSensorSnapshotIdle();
  snap.arming = 0;
  if (manualLeftPct < -1.0f && manualRightPct < -1.0f) {
    snap.robotState = "REVERSING";
  } else if (manualLeftPct > 1.0f && manualRightPct > 1.0f) {
    snap.robotState = "MANUAL_FORWARD";
  } else if (manualLeftPct < manualRightPct) {
    snap.robotState = "TURNING_LEFT";
  } else if (manualLeftPct > manualRightPct) {
    snap.robotState = "TURNING_RIGHT";
  } else {
    snap.robotState = "IDLE";
  }

  /* Only block forward motion on obstacle; allow REVERSE ('r') to back away */
  uint8_t movingForward = (manualLeftPct > 1.0f || manualRightPct > 1.0f) ? 1U : 0U;
  if (obstacleEnabled && obstacleDetected && movingForward) {
    MotorStopAll();
    snap.robotState = "OBSTACLE_DETECTED";
    return;
  }

  /* Apply manual PWM directly (with MotorDrive 1..100% -> min..max mapping) */
  MotorSet(SIDE_LEFT, manualLeftPct);
  MotorSet(SIDE_RIGHT, manualRightPct);
}

/* ---------------- Called from main() -------------------------------------- */
void App_Init(void)
{
  /* cycle counter for encoder debounce */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* pull-up on USART1 RX (PC5) so a floating wire cannot create fake commands */
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_5;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOC, &g);

  /* Ultrasonic HC-SR04 pins: TRIG = PB0 (Arduino A3), ECHO = PA4 (Arduino A2) */
  g.Pin = TRIG_PIN;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = 0;
  HAL_GPIO_Init(TRIG_PORT, &g);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);

  g.Pin = ECHO_PIN;
  g.Mode = GPIO_MODE_IT_RISING_FALLING;
  g.Pull = GPIO_PULLDOWN;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = 0;
  HAL_GPIO_Init(ECHO_PORT, &g);
  HAL_NVIC_SetPriority(EXTI4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  BuzzerInit();

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);   /* ENA PA7  */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);   /* ENB PB10 */
  MotorStopAll();
  btnIdle = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);   /* level when NOT pressed */
  lastCommsRxMs = HAL_GetTick();

  /* Start non-blocking interrupt RX on USART1 (ESP32-C3 BLE) */
  HAL_UART_Receive_IT(&huart1, &usart1RxByte, 1);

  EmitHello();
  PrintParams();
}

void App_Loop(void)
{
  ProcessRxCommands();
  VcpPumpTx();
  ServiceUltrasonic();
  ServiceBuzzer();

  /* Optional communication watchdog safety timeout */
  if (commsTimeoutMs > 0UL && running) {
    if ((HAL_GetTick() - lastCommsRxMs) > commsTimeoutMs) {
      running = 0;
      motorTestAbort = 1;
      MotorStopAll();
      snap.arming = 0;
      snap.robotState = "COMMS_TIMEOUT";
      EmitEvent("COMMS_TIMEOUT", 0, "Watchdog stopped motors after comms timeout");
      PrintParams();
    }
  }

  switch (appMode) {
    case MODE_SENSOR_TEST: ModeSensorTest(); break;
    case MODE_MOTOR_TEST:  ModeMotorTest();  break;
    case MODE_ENCODER_CAL: ModeEncoderCal(); break;
    case MODE_RUN:         ModeRun();        break;
    case MODE_MANUAL:      ModeManual();     break;
    default: MotorStopAll(); break;
  }

  /* Refresh sensors passively when idle in Mode 3; keep live values in Mode 3 running */
  uint8_t refreshIdle = (appMode == MODE_RUN && (!running || snap.arming)) ||
                        (appMode == MODE_ENCODER_CAL);
  ServiceTelemetry(refreshIdle);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_LPUART1_UART_Init();
  /* USER CODE BEGIN 2 */
  App_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  App_Loop();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 16;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 16;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
