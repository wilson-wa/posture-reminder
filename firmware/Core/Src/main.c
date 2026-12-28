/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   Posture reminder firmware (final version, 2026-12-21) - NUCLEO-G474RE
  *          MPU6050 (I2C1 PB8/PB9) -> complementary filter -> state machine
  *          LEDs PA0/PA1/PA4, buzzer PB4 (TIM3_CH1), button B1 PC13 (EXTI),
  *          LPUART1 commands (115200), TIM6 10 ms tick,
  *          OLED 0x3C on the same I2C1 bus, LCD2004 (PCF8574) on its own bus PA9/PA10.
  *  class mode = soft single beep for posture only, no sitting reminder
  *  home mode  = escalating alerts + sitting reminder that only clears
  *               after the sensor counts real steps and waist twists
  *  B1: 1 click = zero, 2 clicks = quiet, 3 clicks = switch class/home, hold 1.5 s = pause
  *
  *  Not used in the final build (code kept, switched OFF by default):
  *  74HC595 LED bar, IR backrest sensor, PIR, DS1302, 2nd MPU6050, HC-05, week log
  *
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
#include <stdlib.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---------------- alert output on PB4 (TIM3_CH1): change ONE line ---------------- */
#define OUT_BUZZER  1      /* passive buzzer: D5 -> 220R -> buzzer -> GND   */
#define OUT_MOTOR   2      /* 1027 vibration motor via NPN transistor       */
#define OUT_SERVO   3      /* SG90 flag: red 5V, brown GND, orange D5       */
#define ALERT_OUT OUT_BUZZER
#define SERVO_DOWN_US 1000  /* flag down pulse width; tune 500..2500 */
#define SERVO_UP_US   2000  /* flag up pulse width;   tune 500..2500 */
#define SERVO_NEEDLE  1     /* 1 = servo works as a posture needle, 0 = flag only */
#define LEARN_MS      (10UL * 1000UL)        /* auto-learn your normal posture for 10 s */
#define ESC_L2_MS     10000 /* alert level 2 after 10 s */
#define ESC_L3_MS     30000 /* alert level 3 after 30 s */

/* ---------------- MPU6050 registers ---------------- */
#define MPU_ADDR        (0x68 << 1)   /* HAL wants 8-bit address */
#define MPU_SMPLRT_DIV  0x19
#define MPU_CONFIG      0x1A          /* digital low-pass filter */
#define MPU_GYRO_CFG    0x1B
#define MPU_ACCEL_CFG   0x1C
#define MPU_ACCEL_XOUT  0x3B          /* 14 bytes: accel xyz, temp, gyro xyz */
#define MPU_PWR_MGMT_1  0x6B
#define MPU_WHO_AM_I    0x75
#define GYRO_LSB_DPS    131.0f        /* +-250 dps range */

/* ---------------- angle maths ---------------- */
#define DT_S            0.01f   /* 10 ms sample period (TIM6) */
#define COMP_K          0.98f   /* complementary filter: 98% gyro, 2% accel */
#define GYRO_CAL_N      100     /* 1 s of samples at boot to measure gyro offset */
#define PITCH_SIGN      1.0f    /* set -1.0f if leaning forward gives negative */
#define ROLL_SIGN       1.0f    /* set -1.0f if left/right are swapped        */
#define HYST_DEG        3.0f    /* must come back 3 deg below limit to clear  */

/* ---------------- modes (v6) ---------------- */
#define MODE_CLASS      1       /* class: quiet-friendly, posture only, soft beep  */
#define MODE_HOME       2       /* home : full alerts + sitting reminder           */
#define SIT_MIN_DEFAULT 50      /* home mode: stand up after 50 min                */
#define SIT_DEMO_S      30      /* >0: stand-up reminder after this many SECONDS (demo/test).
                                   0 = normal: use "set sit <minutes>" (default 50 min) */
#define CLASS_BEEP_MS   15000   /* class mode: one short soft beep every 15 s      */
#define SPLASH_MS       2500    /* OLED shows the new mode name for 2.5 s          */

/* ---------------- step counter: proves you really stood up and walked ---------------- */
/* Walking makes the body bounce up and down about 2 times per second, so the total
 * acceleration |a| goes above and below 1 g. One "up over STEP_HI then down under
 * STEP_LO" = one step. Sitting and typing never makes this pattern 20 times in a row. */
#define STEP_HI_G       1.10f   /* |a| above this = top of a step     */
#define STEP_LO_G       0.95f   /* |a| below this = ready for next    */
#define STEP_MIN_MS     280     /* faster than this is not a real step */
#define STEP_GAP_MS     4000    /* no step for 4 s = walking stopped, count from 0 */
#define WALK_STEPS_DEF  20      /* stand-up task: walk 20 steps ...                   */
#define TWIST_DEF       3       /* ... and twist the waist left-right 3 times         */
#define TWIST_DEG       25.0f   /* turn at least 25 deg to each side for one twist    */

/* ---------------- leave-seat auto pause ---------------- */
#define AWAY_STEPS      8       /* 8 steps in a row = you left the seat -> auto pause */
#define BACK_NOSTEP_MS  8000    /* no step for 8 s ...                                */
#define BACK_STILL_MS   5000    /* ... and body still for 5 s = you sat down again    */
#define STILL_DPS       20.0f   /* turning slower than this = still                   */
#define BREAK_MS        60000UL /* away 1 min or more = real break, sitting timer restarts */

/* ---------------- v8: IR obstacle sensor on the chair backrest ---------------- */
/* Module OUT is LOW when something is in front of it (its own small LED lights too).
 * Taped on the backrest facing forward: LOW = your back is touching / very close.  */
#define IR_PORT         GPIOB
#define IR_PIN          GPIO_PIN_0      /* A3 */
#define IR_ON_MS        300     /* back must stay on the backrest 0.3 s to count  */
#define IR_OFF_MS       1000    /* and off it 1 s to count as leaving             */

/* ---------------- v8: PIR (HC-SR501 OUT -> D9 PC7) ---------------- */
#define PIR_PORT        GPIOC
#define PIR_PIN         GPIO_PIN_7
#define PIR_WAIT_DEF    3       /* minutes with no PIR motion AND no body motion = desk empty */
#define SCREEN_OFF_MS   3000    /* desk empty: show the message 3 s, then screen off        */
#define WELCOME_MS      6000    /* welcome back screen time                                 */

/* ---------------- v8: DS1302 clock module (bit-banged, 3 wires) ---------------- */
#define DS_CLK_PORT     GPIOA
#define DS_CLK_PIN      GPIO_PIN_8      /* D7 */
#define DS_DAT_PORT     GPIOB
#define DS_DAT_PIN      GPIO_PIN_10     /* D6 (in and out) */
#define DS_DAT_N        10              /* pin number, for the MODER bits */
#define DS_RST_PORT     GPIOB
#define DS_RST_PIN      GPIO_PIN_5      /* D4 (called CE in the datasheet) */
#define DS_VALID        0xA5            /* written in DS1302 RAM byte 0 after the time is set */

/* ---------------- head-down (2nd MPU6050 on the head / back of neck) ---------------- */
#define NECK_ADDR       (0x69 << 1)   /* 2nd module: AD0 pin -> 3V3 gives address 0x69 */
#define HEAD_DEG_DEF    20      /* head bent this much more than the back = head down */
#define HEAD_HOLD_MS    5000    /* must stay head-down 5 s before it counts          */

/* ---------------- button ---------------- */
#define LONG_PRESS_MS   1500
#define DOUBLE_CLICK_MS 450     /* clicks closer than this belong together: 2 = quiet, 3 = mode */
#define DEBOUNCE_MS     50
#define PAUSE_MS        (30UL * 60UL * 1000UL)
#define BTN_DOWN_LEVEL  GPIO_PIN_SET  /* NUCLEO-G474RE B1 reads 1 when pressed */

/* ---------------- parameter storage in flash (last page) ---------------- */
#define PARAM_MAGIC_V5  0x50535433UL  /* "PST3" (v5 layout, still readable) */
#define PARAM_MAGIC     0x50535434UL  /* "PST4" (v6: two scene memories) */

/* ---------------- one-week log (RTC + flash page 126) ---------------- */
#define LOG_MAGIC_V1    0x574C4731UL  /* "WLG1" (v5 layout, converted on load) */
#define LOG_MAGIC_V2    0x574C4732UL  /* "WLG2" (v6 layout, converted on load) */
#define LOG_MAGIC       0x574C4733UL  /* "WLG3" (v8: + desk-empty seconds and count) */
#define LOG_DAYS        7
#define LOG_SAVE_MS     (30UL * 60UL * 1000UL)  /* write the log to flash every 30 min */
#define RTC_SET_MAGIC   0x32C0FFEEUL  /* in backup register: clock has been set */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */
typedef enum { ST_NORMAL = 0, ST_TIMING, ST_ALERT, ST_PAUSE } State_t;
static const char *st_name[] = { "NORMAL", "TIMING", "ALERT", "PAUSE" };

/* parameters that can be changed live over UART (and saved to flash) */
static float    p_angle  = 15.0f;   /* theta   : forward lean limit (deg) */
static float    p_roll   = 15.0f;   /* theta_r : side lean limit (deg)    */
static uint32_t p_time_s = 5;       /* N : seconds before posture alert (yellow -> red) */
static float    p_alpha  = 0.1f;    /* alpha : output low-pass factor     */
static uint32_t p_sit_min = SIT_MIN_DEFAULT; /* sitting reminder in home mode (minutes), 0 = off */
static uint32_t sit_limit_ms(void) { return SIT_DEMO_S ? SIT_DEMO_S * 1000UL : p_sit_min * 60000UL; }
static uint32_t p_walk   = WALK_STEPS_DEF;   /* stand-up task: steps to walk               */
static uint32_t p_twist  = TWIST_DEF;        /* stand-up task: waist twists (0 = skip)     */
static uint32_t p_head   = HEAD_DEG_DEF;     /* head-down angle (deg, head vs back)       */
static uint8_t  mode     = MODE_HOME;        /* MODE_CLASS or MODE_HOME (saved in flash)  */

static volatile uint8_t tick_flag = 0;     /* set by TIM6 every 10 ms */

static State_t  state = ST_NORMAL;
static uint32_t over_start = 0;            /* ms when limit was first exceeded */
static uint32_t pause_start = 0;

/* angles */
static float    acc_p = 0, acc_r = 0;      /* accel-only angle (noisy)        */
static float    fus_p = 0, fus_r = 0;      /* gyro + accel fused angle        */
static float    f_pitch = 0, f_roll = 0;   /* after low-pass                  */
static float    zero_pitch = 0, zero_roll = 0;
static float    g_dp = 0, g_dr = 0, g_dacc = 0; /* latest values for screen/PC */
static float    gbias_x = 0, gbias_z = 0;  /* gyro offsets measured at boot   */
static float    gsum_x = 0, gsum_z = 0;
static uint16_t gcal_n = 0;                /* < GYRO_CAL_N = still calibrating */
static float    corr_p = -1.0f, corr_r = 1.0f; /* auto-detect gyro axis direction (start: pitch -1, roll +1) */
static float    prev_acc_p = 0, prev_acc_r = 0;
static float    move_dps = 0;              /* how fast the body is turning     */
static uint8_t  first_sample = 1;
static uint8_t  sensor_ok = 0;

/* sitting timer */
static uint32_t sit_ms = 0;                /* continuous sitting time          */
static uint8_t  sit_alert = 0;
static uint32_t sit_alert_count = 0;
static uint32_t sit_alert_t = 0;           /* when the sitting alert started   */
static uint32_t ok_beep_until = 0;         /* happy double chirp after a real break */

/* step counter */
static float    acc_mag = 1.0f, am_f = 1.0f;   /* total acceleration in g (raw / filtered) */
static uint8_t  step_armed = 1;
static uint32_t last_step_t = 0;
static uint32_t walk_steps = 0;            /* steps in the current walk (resets after 4 s stop) */
static uint32_t steps_total = 0;           /* all steps since power on */

/* head-down (2nd sensor) */
static uint8_t  neck_ok = 0;               /* 1 = 2nd MPU6050 found at 0x69 */
static float    neck_p = 0, neck_f = 0, zero_neck = 0;
static uint8_t  neck_first = 1;
static float    head_rel = 0;              /* head bend minus back bend (deg) */
static uint8_t  head_down = 0;
static uint32_t head_start = 0;
static uint32_t head_ticks = 0;            /* 10 ms ticks with head down (this power-on) */

static uint32_t splash_until = 0;          /* OLED shows the mode name until then */

/* leave-seat auto pause */
static uint8_t  away = 0;                  /* 1 = you are up and walking, timers paused */
static uint32_t away_start = 0, still_ms = 0, away_count = 0;
static uint8_t  ir_on = 0;                /* v8: "ir off" turns the backrest check off */
static uint8_t  back_on = 0;              /* v8: 1 = your back is on the backrest       */
static uint32_t ir_change_t = 0;

/* v8: PIR desk-empty detection */
static uint8_t  pir_on = 0;               /* "pir off" command turns the feature off            */
static uint8_t  pir_alive = 0;            /* 1 = PIR output was seen HIGH once (module is wired) */
static uint8_t  pir_now = 0;              /* PIR output right now                                */
static uint32_t pir_last = 0;             /* last time the PIR saw movement                      */
static uint32_t pir_wait_min = PIR_WAIT_DEF;
static uint8_t  desk_empty = 0;           /* 1 = nobody at the desk: paused, screen and bar off  */
static uint32_t desk_start = 0, desk_count = 0;
static uint32_t welcome_until = 0;        /* welcome back screen                                 */
static uint8_t  oled_off = 0;             /* screen switched off to save power                   */
static uint8_t  ds_ok = 0;                /* DS1302 module answers                               */

/* stand-up task (only while the sitting reminder is on) */
static uint32_t task_steps = 0, task_twists = 0;
static float    gbias_y = 0, gsum_y = 0;   /* gyro Y = turning around the spine (waist twist) */
static float    yaw = 0;                   /* twist angle, slowly pulled back to 0 */
static int8_t   twist_side = 0;            /* last side reached: -1 left, +1 right */
static uint8_t  twist_half = 0;            /* half twists (one side) during the task */

/* output / debug */
static uint8_t  stream = 0, dash = 0, dash_div = 0;
static uint32_t alert_start = 0;           /* when the posture alert started */
#if ALERT_OUT == OUT_SERVO
static uint16_t servo_us = SERVO_DOWN_US;  /* current servo pulse (slew-limited) */
#endif
/* auto-learn (Welford running mean / variance) */
static uint8_t  learning = 0, params_from_flash = 0;
static uint32_t learn_start = 0, learn_n = 0;
static float    lm_p = 0, ls_p = 0, lm_r = 0, ls_r = 0;
#define PAGE_MAIN_MS  8000      /* main page stays 8 s ...           */
#define PAGE_OTHER_MS 4000      /* ... then each extra page 4 s      */
#define PAGE_COUNT    6         /* 0 main, 1 clock, 2 today, 3 week, 4 face, 5 head-down (only with 2nd sensor) */
static int8_t page_fixed = -1;  /* -1 = rotate, 0..5 = stay on that page ("page n" command) */
static uint8_t  quiet = 0;        /* 1 = quiet: lights + screen only, no buzzer/servo/motor */
static uint32_t click_t = 0;
static uint8_t  click_n = 0;      /* short presses waiting to be decided (1, 2 or 3) */
static int8_t   force_out = -1;   /* -1 auto, 0 force off, 1 force on (test) */

/* statistics for "report" and the score */
static uint32_t use_ticks = 0, slouch_ticks = 0, alert_count = 0;

/* button (EXTI) */
static volatile uint32_t btn_down_t = 0;
static volatile uint8_t  btn_event = 0;    /* 1 = short, 2 = long */

/* UART RX ring buffer */
#define RB_SIZE 128
static volatile uint8_t rb[RB_SIZE];
static volatile uint8_t rb_head = 0, rb_tail = 0;
static uint8_t rx_byte;
static char    line[48];
static uint8_t line_len = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ===================== UART helpers (no %f, so no extra linker flag) ===================== */
/* ===================== Bluetooth HC-05 on USART1 (wireless add-on) =====================
 * PA9 = D8 = USART1_TX -> HC-05 RXD,  PA10 = D2 = USART1_RX <- HC-05 TXD,  HC-05 VCC = 5V.
 * 9600 8N1 = HC-05 factory default, so no AT setup is needed.
 * Set up with registers here, so CubeMX does NOT need USART1 enabled.
 * TX is interrupt driven (ring buffer), so the 10 ms loop never waits for slow 9600 baud.
 * If no HC-05 is connected nothing breaks: bytes just go out on an empty pin. */
#define USE_BT      0           /* v8: Bluetooth off, PA9/PA10 now drive the LCD2004 */
#define BT_BAUD     9600
#define BT_TX_SIZE  1024
static volatile uint8_t  bt_tx[BT_TX_SIZE];
static volatile uint16_t bt_tx_head = 0, bt_tx_tail = 0;
static volatile uint32_t bt_drop = 0;      /* whole lines dropped because buffer was full */
static uint8_t bt_dash_div = 0;            /* dashboard lines: send 1 of 3 over BT (about 3 Hz) */

static void bt_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  g.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &g);
  USART1->CR1 = 0;
  USART1->BRR = (HAL_RCC_GetPCLK2Freq() + BT_BAUD / 2) / BT_BAUD;   /* oversampling 16 */
  USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
  HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* queue a whole string for Bluetooth; drop it completely if it does not fit (no half lines) */
static void bt_puts(const char *s)
{
  if (!USE_BT) return;
  uint16_t n = (uint16_t)strlen(s);
  uint16_t used = (uint16_t)((bt_tx_head - bt_tx_tail + BT_TX_SIZE) % BT_TX_SIZE);
  if (n >= BT_TX_SIZE - 1 - used) { bt_drop++; return; }
  for (uint16_t i = 0; i < n; i++) {
    bt_tx[bt_tx_head] = (uint8_t)s[i];
    bt_tx_head = (bt_tx_head + 1) % BT_TX_SIZE;
  }
  USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;  /* start sending in the interrupt */
}

/* USART1 interrupt: received byte -> same command buffer as USB, send next queued byte */
void USART1_IRQHandler(void)
{
  uint32_t isr = USART1->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  if (isr & USART_ISR_RXNE_RXFNE) {
    uint8_t c = (uint8_t)USART1->RDR;
    uint8_t next = (rb_head + 1) % RB_SIZE;
    if (next != rb_tail) { rb[rb_head] = c; rb_head = next; }
  }
  if ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) && (isr & USART_ISR_TXE_TXFNF)) {
    if (bt_tx_tail != bt_tx_head) {
      USART1->TDR = bt_tx[bt_tx_tail];
      bt_tx_tail = (bt_tx_tail + 1) % BT_TX_SIZE;
    } else {
      USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    }
  }
}

/* USB (ST-LINK COM) only */
static void usb_puts(const char *s)
{
  HAL_UART_Transmit(&hlpuart1, (uint8_t *)s, strlen(s), 50);
}

/* every message goes to USB and Bluetooth */
static void uart_puts(const char *s)
{
  usb_puts(s);
  bt_puts(s);
}

/* format float with 1 decimal into buf, e.g. -3.2 */
static char *f1(char *buf, float v)
{
  int x = (int)lroundf(v * 10.0f);
  const char *sign = (x < 0) ? "-" : "";
  if (x < 0) x = -x;
  sprintf(buf, "%s%d.%d", sign, x / 10, x % 10);
  return buf;
}

/* ===================== parameters in flash ===================== */
/* Last flash page: bank 2 page 127 (dual-bank, default) or bank 1 page 127 (single-bank).
 * v6 "PST4" block keeps TWO posture memories: one for class, one for home ("scene memory").
 * An old v5 "PST3" block is still read: its angle/roll go into both memories. */
typedef union {
  struct { uint32_t magic, time_s, sit_min, mode;
           float    angle, roll, alpha, rsv2; } p;              /* v5 layout (PST3) */
  struct { uint32_t magic, time_s, sit_min, mode;
           float    alpha;
           float    angle[2], roll[2];        /* [0] = class, [1] = home */
           uint8_t  learned[2];               /* 1 = this mode has its own learned posture */
           uint8_t  walk, twist, head, rsv[3];
           uint32_t rsv2; } q;                                   /* v6 layout (PST4) */
  uint64_t dw[6];
} ParamBlock_t;

/* the two posture memories in RAM; p_angle / p_roll are the ones in use now */
static float   sc_angle[2] = { 15.0f, 15.0f }, sc_roll[2] = { 15.0f, 15.0f };
static uint8_t sc_learned[2] = { 0, 0 };
#define MI(m) ((m) == MODE_CLASS ? 0 : 1)       /* mode -> memory index */

static uint8_t flash_dual_bank(void) { return (FLASH->OPTR & FLASH_OPTR_DBANK) ? 1 : 0; }
static uint32_t param_addr(void)     { return flash_dual_bank() ? 0x0807F800UL : 0x0807F000UL; }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void params_load(void)
{
  const ParamBlock_t *f = (const ParamBlock_t *)param_addr();
  if (f->p.magic == PARAM_MAGIC_V5) {            /* saved by v5: same limits for both scenes */
    float a = clampf(f->p.angle, 1, 90), r = clampf(f->p.roll, 1, 90);
    sc_angle[0] = sc_angle[1] = a; sc_roll[0] = sc_roll[1] = r;
    sc_learned[0] = sc_learned[1] = 1;
    if (f->p.alpha > 0 && f->p.alpha <= 1)      p_alpha = f->p.alpha;
    if (f->p.time_s >= 1 && f->p.time_s <= 600) p_time_s = f->p.time_s;
    if (f->p.sit_min <= 180)                    p_sit_min = f->p.sit_min;
    if (p_sit_min == 40) p_sit_min = SIT_MIN_DEFAULT;   /* v5 default 40 -> v6 default 50 */
    uart_puts("params: loaded v5 settings (both scenes get the same posture)\r\n");
  } else if (f->q.magic == PARAM_MAGIC) {
    for (int i = 0; i < 2; i++) {
      sc_angle[i] = clampf(f->q.angle[i], 1, 90);
      sc_roll[i]  = clampf(f->q.roll[i], 1, 90);
      sc_learned[i] = f->q.learned[i] == 1;
    }
    if (f->q.alpha > 0 && f->q.alpha <= 1)      p_alpha = f->q.alpha;
    if (f->q.time_s >= 1 && f->q.time_s <= 600) p_time_s = f->q.time_s;
    if (f->q.sit_min <= 180)                    p_sit_min = f->q.sit_min;
    if (f->q.mode == MODE_CLASS || f->q.mode == MODE_HOME) mode = (uint8_t)f->q.mode;
    if (f->q.walk >= 5 && f->q.walk <= 200)     p_walk = f->q.walk;
    if (f->q.twist <= 10)                       p_twist = f->q.twist;
    if (f->q.head >= 5 && f->q.head <= 60)      p_head = f->q.head;
    uart_puts("params: loaded from flash\r\n");
  } else {
    uart_puts("params: defaults (nothing saved yet)\r\n");
  }
  p_angle = sc_angle[MI(mode)]; p_roll = sc_roll[MI(mode)];
  params_from_flash = sc_learned[MI(mode)];      /* 0 = this scene still needs learning */
}

static uint8_t params_save(void)
{
  ParamBlock_t b;
  sc_angle[MI(mode)] = p_angle; sc_roll[MI(mode)] = p_roll;   /* current values belong to this scene */
  memset(&b, 0xFF, sizeof(b));
  b.q.magic = PARAM_MAGIC; b.q.time_s = p_time_s; b.q.sit_min = p_sit_min; b.q.mode = mode;
  b.q.alpha = p_alpha;
  for (int i = 0; i < 2; i++) { b.q.angle[i] = sc_angle[i]; b.q.roll[i] = sc_roll[i]; b.q.learned[i] = sc_learned[i]; }
  b.q.walk = (uint8_t)p_walk; b.q.twist = (uint8_t)p_twist; b.q.head = (uint8_t)p_head;
  b.q.rsv2 = 0;

  FLASH_EraseInitTypeDef er = {0};
  uint32_t page_err = 0, addr = param_addr();
  uint8_t ok = 1;
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  er.TypeErase = FLASH_TYPEERASE_PAGES;
  er.Banks     = flash_dual_bank() ? FLASH_BANK_2 : FLASH_BANK_1;
  er.Page      = 127;
  er.NbPages   = 1;
  if (HAL_FLASHEx_Erase(&er, &page_err) != HAL_OK) ok = 0;
  for (int i = 0; ok && i < (int)(sizeof(b.dw) / 8); i++)
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + 8 * i, b.dw[i]) != HAL_OK) ok = 0;
  HAL_FLASH_Lock();
  return ok;
}

/* ===================== real-time clock (RTC, register level) ===================== */
/* The NUCLEO board has a 32.768 kHz crystal (LSE). If it does not start we fall back
 * to the internal LSI (about 32 kHz, a few % off). The clock keeps running through a
 * reset, but not through unplugging USB (VBAT is tied to 3V3 on the NUCLEO), so the
 * PC dashboard sends "clock ..." every time it connects. */
typedef struct { uint16_t y; uint8_t mo, d, h, mi, s; } DateTime_t;
static uint8_t rtc_src = 0;    /* 1 = LSE crystal, 2 = LSI */

static uint8_t bcd2(uint32_t v) { return (uint8_t)(((v >> 4) & 0xF) * 10 + (v & 0xF)); }
static uint32_t tobcd(uint32_t v) { return ((v / 10) << 4) | (v % 10); }

static void rtc_init(void)
{
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
  (void)RCC->APB1ENR1;
  PWR->CR1 |= PWR_CR1_DBP;                       /* allow writes to the backup domain */
  while (!(PWR->CR1 & PWR_CR1_DBP)) { }

  if ((RCC->BDCR & RCC_BDCR_RTCEN) && (RTC->ICSR & RTC_ICSR_INITS)) {
    rtc_src = ((RCC->BDCR & RCC_BDCR_RTCSEL) == RCC_BDCR_RTCSEL_0) ? 1 : 2;
    RTC->WPR = 0xCA; RTC->WPR = 0x53;
    RTC->CR |= RTC_CR_BYPSHAD;                   /* read the counters directly */
    RTC->WPR = 0xFF;
    return;                                      /* already running (only a reset) */
  }

  RCC->BDCR |= RCC_BDCR_BDRST;                   /* fresh start of the backup domain */
  RCC->BDCR &= ~RCC_BDCR_BDRST;
  RCC->BDCR |= RCC_BDCR_LSEON;
  uint32_t t0 = HAL_GetTick();
  while (!(RCC->BDCR & RCC_BDCR_LSERDY) && HAL_GetTick() - t0 < 2500) { }
  uint32_t prer;
  if (RCC->BDCR & RCC_BDCR_LSERDY) {
    RCC->BDCR |= RCC_BDCR_RTCSEL_0;              /* RTC clock = LSE */
    rtc_src = 1; prer = (127UL << 16) | 255UL;   /* 32768 / 128 / 256 = 1 Hz */
  } else {
    RCC->BDCR &= ~RCC_BDCR_LSEON;
    RCC->CSR |= RCC_CSR_LSION;
    while (!(RCC->CSR & RCC_CSR_LSIRDY)) { }
    RCC->BDCR |= RCC_BDCR_RTCSEL_1;              /* RTC clock = LSI */
    rtc_src = 2; prer = (127UL << 16) | 249UL;   /* 32000 / 128 / 250 = 1 Hz */
  }
  RCC->BDCR |= RCC_BDCR_RTCEN;

  RTC->WPR = 0xCA; RTC->WPR = 0x53;
  RTC->ICSR |= RTC_ICSR_INIT;
  while (!(RTC->ICSR & RTC_ICSR_INITF)) { }
  RTC->PRER = prer;
  RTC->TR = 0;
  RTC->DR = (1UL << 13) | (1UL << 8) | 1UL;      /* 2000-01-01, Monday */
  RTC->CR = RTC_CR_BYPSHAD;                      /* 24 h format, direct reads */
  RTC->ICSR &= ~RTC_ICSR_INIT;
  RTC->WPR = 0xFF;
  TAMP->BKP0R = 0;                               /* clock not set yet */
}

static uint8_t clock_is_set(void) { return TAMP->BKP0R == RTC_SET_MAGIC; }

static void rtc_get(DateTime_t *t)
{
  uint32_t tr, dr, dr2;
  do { dr = RTC->DR; tr = RTC->TR; dr2 = RTC->DR; } while (dr != dr2 || tr != RTC->TR);
  t->y  = 2000 + bcd2(dr >> 16);
  t->mo = bcd2((dr >> 8) & 0x1F);
  t->d  = bcd2(dr & 0x3F);
  t->h  = bcd2((tr >> 16) & 0x3F);
  t->mi = bcd2((tr >> 8) & 0x7F);
  t->s  = bcd2(tr & 0x7F);
}

static uint8_t weekday(int y, int m, int d)      /* 1 = Monday ... 7 = Sunday */
{
  static const int k[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (m < 3) y--;
  int w = (y + y / 4 - y / 100 + y / 400 + k[m - 1] + d) % 7;   /* 0 = Sunday */
  return (uint8_t)(w == 0 ? 7 : w);
}

static void rtc_set(const DateTime_t *t)
{
  RTC->WPR = 0xCA; RTC->WPR = 0x53;
  RTC->ICSR |= RTC_ICSR_INIT;
  while (!(RTC->ICSR & RTC_ICSR_INITF)) { }
  RTC->TR = (tobcd(t->h) << 16) | (tobcd(t->mi) << 8) | tobcd(t->s);
  RTC->DR = (tobcd(t->y - 2000) << 16) | ((uint32_t)weekday(t->y, t->mo, t->d) << 13) |
            (tobcd(t->mo) << 8) | tobcd(t->d);
  RTC->ICSR &= ~RTC_ICSR_INIT;
  RTC->WPR = 0xFF;
  TAMP->BKP0R = RTC_SET_MAGIC;
}

/* ===================== v8: DS1302 clock module (keeps time with its own coin cell) =====================
 * 3 wires, bit-banged: CLK D7 PA8, DAT D6 PB10 (we switch it between output and input), RST/CE D4 PB5.
 * Data goes LSB first. Write: set DAT, CLK up, CLK down. Read: after the 8 command bits the chip puts
 * bit 0 on DAT, we read it, then each CLK up/down gives the next bit. Max clock at 3.3 V is about
 * 1 MHz, we use about 2 us per half period so it is safe even with long Dupont wires.
 * The STM32 RTC still does the time keeping while powered; DS1302 is only read at power-on and
 * written whenever the time is set ("clock ..." command, the dashboard sends it automatically). */
static void us_delay(uint32_t us)
{
  uint32_t t0 = DWT->CYCCNT, n = us * (SystemCoreClock / 1000000UL);
  while (DWT->CYCCNT - t0 < n) { }
}

static void ds_pin(GPIO_TypeDef *p, uint16_t pin, uint8_t v) { if (v) p->BSRR = pin; else p->BRR = pin; }
static void ds_dat_out(void) { DS_DAT_PORT->MODER = (DS_DAT_PORT->MODER & ~(3UL << (DS_DAT_N * 2))) | (1UL << (DS_DAT_N * 2)); }
static void ds_dat_in(void)  { DS_DAT_PORT->MODER &= ~(3UL << (DS_DAT_N * 2)); }

static void ds_write_byte(uint8_t b)
{
  ds_dat_out();
  for (int i = 0; i < 8; i++) {
    ds_pin(DS_DAT_PORT, DS_DAT_PIN, (b >> i) & 1);
    us_delay(2);
    ds_pin(DS_CLK_PORT, DS_CLK_PIN, 1); us_delay(2);
    ds_pin(DS_CLK_PORT, DS_CLK_PIN, 0);
  }
}

static uint8_t ds_read_byte(void)
{
  uint8_t b = 0;
  ds_dat_in();
  for (int i = 0; i < 8; i++) {
    us_delay(2);
    if (DS_DAT_PORT->IDR & DS_DAT_PIN) b |= (uint8_t)(1u << i);
    ds_pin(DS_CLK_PORT, DS_CLK_PIN, 1); us_delay(2);
    ds_pin(DS_CLK_PORT, DS_CLK_PIN, 0);
  }
  return b;
}

static void ds_start(void) { ds_pin(DS_CLK_PORT, DS_CLK_PIN, 0); ds_pin(DS_RST_PORT, DS_RST_PIN, 1); us_delay(4); }
static void ds_stop(void)  { ds_pin(DS_RST_PORT, DS_RST_PIN, 0); ds_pin(DS_CLK_PORT, DS_CLK_PIN, 0); us_delay(4); }

static void ds_write(uint8_t cmd, uint8_t v) { ds_start(); ds_write_byte(cmd); ds_write_byte(v); ds_stop(); }
static uint8_t ds_read(uint8_t cmd)          { ds_start(); ds_write_byte(cmd | 1); uint8_t v = ds_read_byte(); ds_stop(); return v; }

static uint8_t ds_init(void)                 /* returns 1 if the module answers */
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* cycle counter for us_delay */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = DS_CLK_PIN;  HAL_GPIO_Init(DS_CLK_PORT, &g);
  g.Pin = DS_RST_PIN;  HAL_GPIO_Init(DS_RST_PORT, &g);
  g.Pull = GPIO_PULLDOWN;                           /* if DAT is not wired it reads 0 */
  g.Pin = DS_DAT_PIN;  HAL_GPIO_Init(DS_DAT_PORT, &g);
  ds_stop();
  ds_write(0x8E, 0x00);                             /* write protect off */
  ds_write(0xC2, 0x5A);                             /* RAM byte 1: test pattern */
  if (ds_read(0xC2) != 0x5A) return 0;
  ds_write(0xC2, 0xA5);
  if (ds_read(0xC2) != 0xA5) return 0;
  return 1;
}

static uint8_t ds_get(DateTime_t *t)               /* returns 1 if the stored time is valid */
{
  uint8_t r[8];
  if (!ds_ok || ds_read(0xC0) != DS_VALID) return 0;   /* RAM byte 0: time was set by us */
  ds_start(); ds_write_byte(0xBF);                 /* clock burst read: 8 registers */
  for (int i = 0; i < 8; i++) r[i] = ds_read_byte();
  ds_stop();
  if (r[0] & 0x80) return 0;                       /* CH bit: clock halted (battery was out) */
  t->s  = bcd2(r[0] & 0x7F);
  t->mi = bcd2(r[1] & 0x7F);
  t->h  = bcd2(r[2] & 0x3F);                       /* we always write 24 h format */
  t->d  = bcd2(r[3] & 0x3F);
  t->mo = bcd2(r[4] & 0x1F);
  t->y  = 2000 + bcd2(r[6]);
  if (t->mo < 1 || t->mo > 12 || t->d < 1 || t->d > 31 || t->h > 23 || t->mi > 59 || t->s > 59) return 0;
  return 1;
}

static void ds_set(const DateTime_t *t)
{
  if (!ds_ok) return;
  ds_write(0x8E, 0x00);                            /* write protect off */
  ds_start(); ds_write_byte(0xBE);                 /* clock burst write */
  ds_write_byte((uint8_t)tobcd(t->s));             /* CH = 0: clock runs */
  ds_write_byte((uint8_t)tobcd(t->mi));
  ds_write_byte((uint8_t)tobcd(t->h));             /* bit 7 = 0: 24 h */
  ds_write_byte((uint8_t)tobcd(t->d));
  ds_write_byte((uint8_t)tobcd(t->mo));
  ds_write_byte(weekday(t->y, t->mo, t->d));
  ds_write_byte((uint8_t)tobcd(t->y - 2000));
  ds_write_byte(0x00);                             /* write protect stays off */
  ds_stop();
  ds_write(0xC0, DS_VALID);
}

static void print_ds(void)
{
  char msg[96];
  DateTime_t t;
  if (!ds_ok) { uart_puts("DS1302: not found (check D7 CLK, D6 DAT, D4 RST, VCC 3.3V, GND)\r\n"); return; }
  if (!ds_get(&t)) { uart_puts("DS1302: found, time NOT set yet (type: clock 2026-12-14 10:30:00)\r\n"); return; }
  sprintf(msg, "DS1302: %04u-%02u-%02u %02u:%02u:%02u (battery clock)\r\n", t.y, t.mo, t.d, t.h, t.mi, t.s);
  uart_puts(msg);
}

/* ===================== one-week log in flash ===================== */
/* One record per day (112 bytes). days[0] is today, days[6] is 6 days ago.
 * hu[h] / hs[h] = seconds used / seconds slouching during hour h (0..23). */
typedef struct {
  uint16_t y; uint8_t mo, d;       /* y = 0: date unknown (clock not set) */
  uint32_t use_s, slouch_s;
  uint16_t alerts, sit_alerts;
  uint16_t hu[24], hs[24];
  uint32_t head_s;                 /* v6: seconds with head down (needs 2nd sensor) */
  uint32_t class_s;                /* v6: seconds used in class mode               */
  uint32_t desk_s;                 /* v8: seconds the desk was empty (PIR)         */
  uint16_t desk_n, rsv2;           /* v8: times you left the desk                  */
} DayLog_t;
typedef struct {                   /* v6/v7 record, only used to convert old flash data */
  uint16_t y; uint8_t mo, d;
  uint32_t use_s, slouch_s;
  uint16_t alerts, sit_alerts;
  uint16_t hu[24], hs[24];
  uint32_t head_s, class_s;
} DayLogV2_t;
typedef struct {                   /* v5 record, only used to convert old flash data */
  uint16_t y; uint8_t mo, d;
  uint32_t use_s, slouch_s;
  uint16_t alerts, sit_alerts;
  uint16_t hu[24], hs[24];
} DayLogV1_t;
typedef union {
  struct { uint32_t magic, rsv; DayLog_t day[LOG_DAYS]; } b;
  uint64_t dw[(8 + LOG_DAYS * sizeof(DayLog_t) + 7) / 8];
} LogBlock_t;

static LogBlock_t lg;
#define days (lg.b.day)
static uint32_t log_saved_t = 0;
static uint8_t  log_dirty = 0;
static uint16_t log_sub = 0, log_use_sub = 0, log_sl_sub = 0, log_hd_sub = 0;   /* 10 ms ticks inside the current second */

static uint32_t log_addr(void) { return flash_dual_bank() ? 0x0807F000UL : 0x0807E000UL; }  /* page 126 */

#define USE_WEEKLOG 0   /* 0 = week log removed: counters stay in RAM only, nothing saved to flash, no week pages */
static uint8_t log_save(void)
{
  if (!USE_WEEKLOG) return 1;
  FLASH_EraseInitTypeDef er = {0};
  uint32_t page_err = 0, addr = log_addr();
  uint8_t ok = 1;
  lg.b.magic = LOG_MAGIC; lg.b.rsv = 0;
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  er.TypeErase = FLASH_TYPEERASE_PAGES;
  er.Banks     = flash_dual_bank() ? FLASH_BANK_2 : FLASH_BANK_1;
  er.Page      = 126;
  er.NbPages   = 1;
  if (HAL_FLASHEx_Erase(&er, &page_err) != HAL_OK) ok = 0;
  for (uint32_t i = 0; ok && i < sizeof(lg.dw) / 8; i++)
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + 8 * i, lg.dw[i]) != HAL_OK) ok = 0;
  HAL_FLASH_Lock();
  log_saved_t = HAL_GetTick(); log_dirty = 0;
  return ok;
}

static void log_shift(void)                      /* start a new empty "today" */
{
  memmove(&days[1], &days[0], sizeof(DayLog_t) * (LOG_DAYS - 1));
  memset(&days[0], 0, sizeof(DayLog_t));
}

static void log_merge_into_1(void)               /* add days[0] into days[1], drop days[0] */
{
  DayLog_t *a = &days[1], *b = &days[0];
  a->use_s += b->use_s; a->slouch_s += b->slouch_s;
  a->alerts += b->alerts; a->sit_alerts += b->sit_alerts;
  a->head_s += b->head_s; a->class_s += b->class_s;
  a->desk_s += b->desk_s; a->desk_n += b->desk_n;
  for (int h = 0; h < 24; h++) { a->hu[h] += b->hu[h]; a->hs[h] += b->hs[h]; }
  memmove(&days[0], &days[1], sizeof(DayLog_t) * (LOG_DAYS - 1));
  memset(&days[LOG_DAYS - 1], 0, sizeof(DayLog_t));
}

/* make days[0] belong to today's date (call after boot and after the clock is set) */
static uint8_t log_sync_date(void)   /* returns 1 if a new day was started */
{
  DateTime_t t;
  if (!clock_is_set()) return 0;
  rtc_get(&t);
  if (days[0].y == t.y && days[0].mo == t.mo && days[0].d == t.d) return 0;
  if (days[0].y == 0) {                          /* data collected before the clock was set */
    if (days[1].y == t.y && days[1].mo == t.mo && days[1].d == t.d) log_merge_into_1();
    else { days[0].y = t.y; days[0].mo = t.mo; days[0].d = t.d; }
  } else {                                       /* a new day started */
    log_shift();
    days[0].y = t.y; days[0].mo = t.mo; days[0].d = t.d;
    log_dirty = 1;
    return 1;
  }
  log_dirty = 1;
  return 0;
}

static void log_load(void)
{
  if (!USE_WEEKLOG) { memset(&lg, 0, sizeof(lg)); return; }
  const LogBlock_t *f = (const LogBlock_t *)log_addr();
  if (f->b.magic == LOG_MAGIC) { memcpy(&lg, f, sizeof(lg)); uart_puts("week log: loaded from flash\r\n"); }
  else if (f->b.magic == LOG_MAGIC_V1) {         /* v5 log: copy day by day, new fields start at 0 */
    const DayLogV1_t *o = (const DayLogV1_t *)((const uint8_t *)f + 8);
    memset(&lg, 0, sizeof(lg));
    for (int i = 0; i < LOG_DAYS; i++) memcpy(&days[i], &o[i], sizeof(DayLogV1_t));
    log_dirty = 1;
    uart_puts("week log: converted from v5\r\n");
  }
  else if (f->b.magic == LOG_MAGIC_V2) {         /* v6/v7 log: desk fields start at 0 */
    const DayLogV2_t *o = (const DayLogV2_t *)((const uint8_t *)f + 8);
    memset(&lg, 0, sizeof(lg));
    for (int i = 0; i < LOG_DAYS; i++) memcpy(&days[i], &o[i], sizeof(DayLogV2_t));
    log_dirty = 1;
    uart_puts("week log: converted from v7\r\n");
  }
  else                         { memset(&lg, 0, sizeof(lg)); uart_puts("week log: empty\r\n"); }
  if (clock_is_set()) log_sync_date();
  else if (days[0].y != 0) log_shift();          /* unknown date: collect in a new record */
  log_saved_t = HAL_GetTick();
}

/* called every 10 ms */
static void log_step(uint32_t now, uint8_t in_use, uint8_t slouch, uint8_t headdn)
{
  static uint16_t log_dk_sub = 0;
  log_use_sub += in_use; log_sl_sub += slouch; log_hd_sub += headdn; log_dk_sub += desk_empty;
  if (++log_sub < 100) return;                   /* once per second from here */
  log_sub = 0;
  uint8_t hr = 0;
  uint8_t new_day = 0;
  if (clock_is_set()) { DateTime_t t; rtc_get(&t); hr = t.h; new_day = log_sync_date(); }
  uint8_t timed = clock_is_set();                /* hour table only when the real time is known */
  if (log_use_sub >= 50) { days[0].use_s++;    if (timed) days[0].hu[hr]++; log_dirty = 1; }
  if (log_sl_sub  >= 50) { days[0].slouch_s++; if (timed) days[0].hs[hr]++; }
  if (log_hd_sub  >= 50) days[0].head_s++;
  if (log_dk_sub  >= 50) days[0].desk_s++;
  if (log_use_sub >= 50 && mode == MODE_CLASS) days[0].class_s++;
  log_use_sub = log_sl_sub = log_hd_sub = log_dk_sub = 0;
  if (new_day || (log_dirty && now - log_saved_t >= LOG_SAVE_MS)) log_save();   /* yesterday is kept for sure */
}

static void print_clock(void)
{
  char msg[128];
  DateTime_t t; rtc_get(&t);
  sprintf(msg, "clock %04u-%02u-%02u %02u:%02u:%02u src=%s %s\r\n", t.y, t.mo, t.d, t.h, t.mi, t.s,
          rtc_src == 1 ? "LSE" : "LSI", clock_is_set() ? "set" : "NOT SET (type: clock 2026-12-07 10:30:00)");
  uart_puts(msg);
}

static void print_week(uint8_t csv)
{
  char msg[300];
  if (!csv) uart_puts("date        use(min) slouch(min)  slouch%  alerts  sit_alerts  head_down(min)  class(min)  desk_empty(min)  left_desk\r\n");
  for (int i = LOG_DAYS - 1; i >= 0; i--) {
    DayLog_t *d = &days[i];
    if (d->use_s == 0 && d->y == 0) continue;
    if (csv) {                                   /* W,y,m,d,use_s,slouch_s,alerts,sit_alerts,hu0..23(min),hs0..23(min),head_s,class_s */
      int n = sprintf(msg, "W,%u,%u,%u,%lu,%lu,%u,%u", d->y, d->mo, d->d, d->use_s, d->slouch_s, d->alerts, d->sit_alerts);
      for (int h = 0; h < 24; h++) n += sprintf(msg + n, ",%u", (d->hu[h] + 30) / 60);
      for (int h = 0; h < 24; h++) n += sprintf(msg + n, ",%u", (d->hs[h] + 30) / 60);
      n += sprintf(msg + n, ",%lu,%lu,%lu,%u", d->head_s, d->class_s, d->desk_s, d->desk_n);   /* v6: 2 + v8: 2 extra columns */
      strcpy(msg + n, "\r\n");
    } else {
      char date[16];
      if (d->y) sprintf(date, "%04u-%02u-%02u", d->y, d->mo, d->d); else strcpy(date, "(no date) ");
      sprintf(msg, "%s  %8lu %11lu  %6lu%%  %6u  %10u  %14lu  %10lu  %15lu  %9u%s\r\n", date, d->use_s / 60, d->slouch_s / 60,
              d->use_s ? d->slouch_s * 100 / d->use_s : 0, d->alerts, d->sit_alerts,
              d->head_s / 60, d->class_s / 60, d->desk_s / 60, d->desk_n, i == 0 ? "  <- today" : "");
    }
    uart_puts(msg);
  }
  if (csv) uart_puts("W,end\r\n");
}

/* ===================== MPU6050 ===================== */
static void mpu_write(uint8_t reg, uint8_t val)
{
  HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, 1, &val, 1, 20);
}

static uint8_t mpu_init(void)
{
  uint8_t who = 0;
  char msg[48];
  if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, MPU_WHO_AM_I, 1, &who, 1, 20) != HAL_OK) {
    uart_puts("ERR MPU6050 no ACK (check wiring / address)\r\n");
    return 0;
  }
  sprintf(msg, "WHO_AM_I = 0x%02X\r\n", who);
  uart_puts(msg);
  if (who != 0x68) return 0;
  mpu_write(MPU_PWR_MGMT_1, 0x01);  /* wake up, clock = gyro X PLL (more stable) */
  mpu_write(MPU_SMPLRT_DIV, 9);     /* 1 kHz / (1+9) = 100 Hz */
  mpu_write(MPU_CONFIG, 0x03);      /* on-chip low-pass about 44 Hz */
  mpu_write(MPU_GYRO_CFG, 0x00);    /* +-250 dps */
  mpu_write(MPU_ACCEL_CFG, 0x00);   /* +-2 g */
  gcal_n = 0; gsum_x = gsum_y = gsum_z = 0;  /* measure gyro offset again */
  first_sample = 1;
  return 1;
}

/* Read accel + gyro and update the angles. 0 = I2C error.
 * Module stands upright on the upper back: Y axis points up.
 * pitch (lean forward) turns around X, roll (lean sideways) turns around Z. */
static uint8_t mpu_update(void)
{
  uint8_t d[14];
  if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, MPU_ACCEL_XOUT, 1, d, 14, 5) != HAL_OK)
    return 0;
  int16_t ax = (int16_t)((d[0]  << 8) | d[1]);    /* high byte first */
  int16_t ay = (int16_t)((d[2]  << 8) | d[3]);
  int16_t az = (int16_t)((d[4]  << 8) | d[5]);
  int16_t gx = (int16_t)((d[8]  << 8) | d[9]);
  int16_t gy = (int16_t)((d[10] << 8) | d[11]);
  int16_t gz = (int16_t)((d[12] << 8) | d[13]);

  /* total acceleration in g (16384 LSB per g at +-2 g): about 1.0 when still */
  acc_mag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az) / 16384.0f;

  /* 1) angle from gravity: correct on average but shaky when you move */
  acc_p = atan2f((float)az, (float)ay) * 57.2958f;
  acc_r = atan2f((float)ax, (float)ay) * 57.2958f;

  /* 2) gyro offset: average the first second while the board is still */
  if (gcal_n < GYRO_CAL_N) {
    gsum_x += gx; gsum_y += gy; gsum_z += gz;
    if (++gcal_n == GYRO_CAL_N) {
      gbias_x = gsum_x / GYRO_CAL_N; gbias_y = gsum_y / GYRO_CAL_N; gbias_z = gsum_z / GYRO_CAL_N;
      uart_puts("gyro calibrated\r\n");
    }
    fus_p = acc_p; fus_r = acc_r;
    prev_acc_p = acc_p; prev_acc_r = acc_r;
    return 1;
  }

  /* 3) turn speed (deg/s) */
  float rp = (gx - gbias_x) / GYRO_LSB_DPS;
  float rr = (gz - gbias_z) / GYRO_LSB_DPS;
  float ry = (gy - gbias_y) / GYRO_LSB_DPS;      /* twist speed around the spine */
  move_dps = sqrtf(rp * rp + rr * rr + ry * ry);
  yaw = 0.995f * (yaw + ry * DT_S);              /* leaky: drifts back to 0 in a few seconds */

  /* 4) find which way each gyro axis turns compared with the accel angle.
   *    When moving, d(accel angle)/dt and gyro speed have the same sign if the
   *    direction is right. Summing their product decides the sign by itself. */
  if (fabsf(rp) > 15.0f) corr_p += ((acc_p - prev_acc_p) / DT_S) * rp;
  if (fabsf(rr) > 15.0f) corr_r += ((acc_r - prev_acc_r) / DT_S) * rr;
  prev_acc_p = acc_p; prev_acc_r = acc_r;
  if (corr_p < 0) rp = -rp;
  if (corr_r < 0) rr = -rr;

  /* 5) complementary filter: gyro for quick smooth changes, accel to stop drift */
  fus_p = COMP_K * (fus_p + rp * DT_S) + (1.0f - COMP_K) * acc_p;
  fus_r = COMP_K * (fus_r + rr * DT_S) + (1.0f - COMP_K) * acc_r;
  return 1;
}

/* ===================== 2nd MPU6050 on the head (optional) ===================== */
/* Why a 2nd sensor: the main sensor is on the upper back, so it only knows how the BACK
 * leans. Looking down at a phone bends the NECK while the back can stay straight, so the
 * back sensor cannot see it. A 2nd module on the back of the head (cap / headband) or
 * high on the neck measures the head; head-down = head angle minus back angle. */
static uint8_t neck_init(void)
{
  uint8_t who = 0, v;
  if (HAL_I2C_Mem_Read(&hi2c1, NECK_ADDR, MPU_WHO_AM_I, 1, &who, 1, 20) != HAL_OK) return 0;
  if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x72 && who != 0x98) return 0;
  v = 0x01; HAL_I2C_Mem_Write(&hi2c1, NECK_ADDR, MPU_PWR_MGMT_1, 1, &v, 1, 20);
  v = 9;    HAL_I2C_Mem_Write(&hi2c1, NECK_ADDR, MPU_SMPLRT_DIV, 1, &v, 1, 20);
  v = 0x03; HAL_I2C_Mem_Write(&hi2c1, NECK_ADDR, MPU_CONFIG, 1, &v, 1, 20);
  v = 0x00; HAL_I2C_Mem_Write(&hi2c1, NECK_ADDR, MPU_ACCEL_CFG, 1, &v, 1, 20);
  neck_first = 1;
  return 1;
}

static void neck_update(void)
{
  uint8_t d[6];
  if (!neck_ok) return;
  if (HAL_I2C_Mem_Read(&hi2c1, NECK_ADDR, MPU_ACCEL_XOUT, 1, d, 6, 5) != HAL_OK) {
    neck_ok = 0; head_down = 0;
    uart_puts("ERR 2nd sensor (head) lost, type: neck\r\n");
    return;
  }
  int16_t ay = (int16_t)((d[2] << 8) | d[3]);
  int16_t az = (int16_t)((d[4] << 8) | d[5]);
  neck_p = atan2f((float)az, (float)ay) * 57.2958f * PITCH_SIGN;   /* same mounting as the back one */
  if (neck_first) { neck_f = neck_p; zero_neck = neck_p; neck_first = 0; }
  neck_f += 0.05f * (neck_p - neck_f);           /* slow low-pass: walking shakes the head */
}

/* call every 10 ms after the back angle dp is known */
static void head_step(float dp, uint32_t now)
{
  if (!neck_ok || away) { head_down = 0; head_start = 0; return; }
  head_rel = (neck_f - zero_neck) - dp;          /* how much MORE the head bends than the back */
  if (!head_down) {
    if (head_rel > (float)p_head) {
      if (!head_start) head_start = now;
      if (now - head_start >= HEAD_HOLD_MS) {
        head_down = 1;
        char msg[40]; sprintf(msg, "EVT t=%lu HEAD_DOWN\r\n", now); uart_puts(msg);
      }
    } else head_start = 0;
  } else if (head_rel < (float)p_head - 5.0f) {
    head_down = 0; head_start = 0;
    char msg[40]; sprintf(msg, "EVT t=%lu HEAD_UP\r\n", now); uart_puts(msg);
  }
  if (head_down) head_ticks++;
}

/* ===================== LEDs ===================== */
static void leds(uint8_t g, uint8_t y, uint8_t r)
{
  HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, g ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_Y_GPIO_Port, LED_Y_Pin, y ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, r ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ===================== alert output on PB4 / TIM3_CH1 (1 MHz count) ===================== */
static void out_init(void)
{
#if ALERT_OUT == OUT_SERVO
  __HAL_TIM_SET_AUTORELOAD(&htim3, 20000 - 1);   /* 20 ms = 50 Hz */
#elif ALERT_OUT == OUT_BUZZER
  __HAL_TIM_SET_AUTORELOAD(&htim3, 500 - 1);     /* 2 kHz tone    */
#else
  __HAL_TIM_SET_AUTORELOAD(&htim3, 1000 - 1);    /* 1 kHz PWM     */
#endif
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

/* mode 0 = quiet, 1..3 = posture alert level (gets more urgent), 4 = sitting too long,
 * 5 = class mode posture alert (one short soft beep every 15 s), 6 = "well done" double chirp.
 * dp = current forward lean, used by the servo needle. */
static void out_update(uint8_t mode, uint32_t now, float dp)
{
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1;
  uint8_t on;
  if (force_out == 1) {                         /* test: always on */
#if ALERT_OUT == OUT_SERVO
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, SERVO_UP_US);
#elif ALERT_OUT == OUT_BUZZER
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr / 2);
#else
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, arr);
#endif
    return;
  }
  if (force_out == 0) mode = 0;

  switch (mode) {
  case 1:  on = (now % 2000) < 150; break;                   /* level 1: short beep every 2 s */
  case 2:  on = (now % 1000) < 500; break;                   /* level 2: beep 0.5 s on / off  */
  case 3:  on = (now % 300)  < 150; break;                   /* level 3: fast urgent beeps    */
  case 4:  { uint32_t k = now % 3000;                        /* sitting: 3 short beeps / 3 s  */
             on = (k < 600) && ((k / 100) % 2 == 0); } break;
  case 5:  on = ((now - alert_start) % CLASS_BEEP_MS) < 60; break;   /* class: tiny beep */
  case 6:  { uint32_t left = ok_beep_until - now;            /* 2 quick chirps */
             on = (left > 300) || (left > 50 && left <= 150); } break;
  default: on = 0;
  }

#if ALERT_OUT == OUT_SERVO
  /* needle: 0 deg lean = DOWN, 2 x limit = UP. alerts make it wave. */
  float span = SERVO_UP_US - SERVO_DOWN_US;
  float target;
  if (mode == 3 || mode == 4) {
    target = ((now / 400) % 2) ? SERVO_UP_US : SERVO_UP_US - span * 0.4f;   /* wave */
  } else if (SERVO_NEEDLE) {
    float k = dp / (p_angle * 2.0f);
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    target = SERVO_DOWN_US + span * k;
  } else {
    target = mode ? SERVO_UP_US : SERVO_DOWN_US;
  }
  /* move at most 40 us per 10 ms so the needle is smooth, ignore tiny jitter */
  float diff = target - servo_us;
  if (diff >  40) diff =  40;
  if (diff < -40) diff = -40;
  if (fabsf(target - servo_us) > 8) servo_us += (int16_t)diff;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, servo_us);
  (void)on; (void)arr;
#elif ALERT_OUT == OUT_BUZZER
  /* 50% duty = loudest; class mode uses a very thin pulse, which sounds much softer */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, on ? (mode == 5 ? arr / 25 : arr / 2) : 0);
  (void)dp;
#else
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, on ? arr * 7 / 10 : 0); /* 70% motor */
  (void)dp;
#endif
}

/* alert level from how long the posture alert has lasted */
static uint8_t alert_level(uint32_t now)
{
  uint32_t t = now - alert_start;
  return t >= ESC_L3_MS ? 3 : (t >= ESC_L2_MS ? 2 : 1);
}

/* ===================== auto-learn your normal posture ===================== */
static void learn_begin(uint32_t now)
{
  learning = 1; learn_start = now; learn_n = 0;
  lm_p = ls_p = lm_r = ls_r = 0;
  uart_puts(mode == MODE_CLASS ? "LEARN start (class): sit normally for 30 seconds\r\n"
                                : "LEARN start (home): sit normally for 30 seconds\r\n");
}

static void learn_step(float dp, float dr, uint32_t now)
{
  /* Welford: running mean and variance without storing samples */
  learn_n++;
  float d1 = dp - lm_p;  lm_p += d1 / learn_n;  ls_p += d1 * (dp - lm_p);
  float d2 = dr - lm_r;  lm_r += d2 / learn_n;  ls_r += d2 * (dr - lm_r);
  if (now - learn_start < LEARN_MS) return;

  float sd_p = sqrtf(ls_p / learn_n), sd_r = sqrtf(ls_r / learn_n);
  /* limit = your usual angle + 4 x your usual sway + 6 deg margin, kept in 10..35 */
  float a = lm_p + 4.0f * sd_p + 6.0f;
  float r = fabsf(lm_r) + 4.0f * sd_r + 6.0f;
  p_angle = a < 10 ? 10 : (a > 35 ? 35 : a);
  p_roll  = r < 10 ? 10 : (r > 35 ? 35 : r);
  learning = 0;
  sc_learned[MI(mode)] = 1;                       /* scene memory: this mode now has its own posture */
  params_from_flash = 1;

  char msg[140], b1[12], b2[12], b3[12], b4[12];
  sprintf(msg, "LEARN done (%s): mean=%s sd=%s -> angle=%s roll=%s, saved\r\n",
          mode == MODE_CLASS ? "class" : "home",
          f1(b1, lm_p), f1(b2, sd_p), f1(b3, p_angle), f1(b4, p_roll));
  uart_puts(msg);
  if (!params_save()) uart_puts("ERR flash write failed\r\n");
}

/* ===================== posture state machine (every 10 ms) ===================== */
static void set_state(State_t s, uint32_t now)
{
  char msg[48];
  state = s;
  sprintf(msg, "EVT t=%lu %s\r\n", now, st_name[s]);
  uart_puts(msg);                 /* timestamps for acceptance test A3 */
}

/* v8: read the backrest IR sensor (with a small delay so one flicker does not count).
 * Input has a pull-up: if the module is not wired the pin reads HIGH = "not on backrest",
 * so everything works exactly like v7. */
static void ir_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Pin = IR_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IR_PORT, &g);
}

static void ir_step(uint32_t now)
{
  uint8_t raw = ir_on && HAL_GPIO_ReadPin(IR_PORT, IR_PIN) == GPIO_PIN_RESET;   /* LOW = back there */
  if (raw == back_on) { ir_change_t = now; return; }
  if (now - ir_change_t >= (raw ? IR_ON_MS : IR_OFF_MS)) {
    back_on = raw; ir_change_t = now;
    uart_puts(back_on ? "EVT BACKREST on\r\n" : "EVT BACKREST off\r\n");
  }
}

static void fsm_step(float dp, float dr, uint32_t now)
{
  /* v8: forward lean only counts when your back is NOT on the backrest.
   * Leaning on the backrest = supported back, so no slouch alert even if the angle moved. */
  uint8_t fwd   = (dp > p_angle) && !back_on;
  uint8_t over  = fwd || (fabsf(dr) > p_roll);
  uint8_t clear = (dp < p_angle - HYST_DEG || back_on) && (fabsf(dr) < p_roll - HYST_DEG);

  switch (state) {
  case ST_NORMAL:
    if (over) { over_start = now; set_state(ST_TIMING, now); }
    break;
  case ST_TIMING:
    if (!over) set_state(ST_NORMAL, now);
    else if (now - over_start >= p_time_s * 1000UL) {
      alert_count++; days[0].alerts++;
      alert_start = now;
      set_state(ST_ALERT, now);
      uart_puts("WARN please sit up straight\r\n");
    }
    break;
  case ST_ALERT:
    if (clear) set_state(ST_NORMAL, now);
    break;
  case ST_PAUSE:
    if (now - pause_start >= PAUSE_MS) set_state(ST_NORMAL, now);
    break;
  }

  if (state != ST_PAUSE && !away) use_ticks++;
  if (state == ST_TIMING || state == ST_ALERT) slouch_ticks++;
}

/* score 0..100 = share of time with good posture today */
static uint32_t score(void)
{
  if (use_ticks < 100) return 100;
  return (use_ticks - slouch_ticks) * 100UL / use_ticks;
}

/* ===================== v7: 8-LED bar on a 74HC595 shift register ===================== */
/* wiring: D11 PA7 -> pin 14 SER (data), D12 PA6 -> pin 11 SRCLK (clock), D10 PB6 -> pin 12 RCLK (latch)
 *         pin 16 VCC + pin 10 SRCLR -> 3V3, pin 8 GND + pin 13 OE -> GND, Q0..Q7 -> 330R -> LED -> GND
 * home mode : the 50-min sitting timer fills the bar one LED at a time (next LED blinks slowly)
 * stand-up  : bar shows task progress (walk + twist), LEDs still to go blink fast
 * task done : 1.5 s running light, then the bar starts again from empty
 * class mode, pause, learning, sit timer off : bar dark (do not disturb in class) */
#define BAR_DATA_PORT  GPIOA
#define BAR_DATA_PIN   GPIO_PIN_7       /* D11 */
#define BAR_CLK_PORT   GPIOA
#define BAR_CLK_PIN    GPIO_PIN_6       /* D12 */
#define BAR_LATCH_PORT GPIOB
#define BAR_LATCH_PIN  GPIO_PIN_6       /* D10 */
static uint8_t  bar_on = 0;             /* v8: off by default, the LCD2004 is the bar now; "bar on" turns it on */
static int16_t  bar_shown = -1;         /* last byte sent (-1 = nothing sent yet) */
static uint32_t bar_party_until = 0;    /* running light after the task is done */
static uint32_t bar_test_until = 0;     /* "bar test" running light */
static uint8_t  bar_hold_v = 0;         /* "bar 0x0F" command: show this pattern ... */
static uint32_t bar_hold_until = 0;     /* ... until then */

static void bar_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = BAR_DATA_PIN | BAR_CLK_PIN;  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = BAR_LATCH_PIN;               HAL_GPIO_Init(GPIOB, &g);
  BAR_DATA_PORT->BRR = BAR_DATA_PIN; BAR_CLK_PORT->BRR = BAR_CLK_PIN; BAR_LATCH_PORT->BRR = BAR_LATCH_PIN;
}

/* bit i of v = Q i. Send bit 7 first: after 8 clocks it has moved down to Q7. */
static void bar_write(uint8_t v)
{
  if ((int16_t)v == bar_shown) return;              /* nothing changed: do not touch the pins */
  for (int8_t i = 7; i >= 0; i--) {
    if (v & (1u << i)) BAR_DATA_PORT->BSRR = BAR_DATA_PIN; else BAR_DATA_PORT->BRR = BAR_DATA_PIN;
    BAR_CLK_PORT->BSRR = BAR_CLK_PIN;               /* rising edge: shift one bit in */
    __NOP(); __NOP(); __NOP(); __NOP();
    BAR_CLK_PORT->BRR = BAR_CLK_PIN;
  }
  BAR_LATCH_PORT->BSRR = BAR_LATCH_PIN;             /* rising edge: copy to Q0..Q7 */
  __NOP(); __NOP(); __NOP(); __NOP();
  BAR_LATCH_PORT->BRR = BAR_LATCH_PIN;
  bar_shown = v;
}

static uint8_t bar_fill(uint32_t n)                 /* n LEDs on from Q0 up */
{
  return n >= 8 ? 0xFF : (uint8_t)((1u << n) - 1u);
}

static uint8_t bar_chase(uint32_t now)              /* one LED runs back and forth */
{
  uint32_t k = (now / 60) % 14;
  return (uint8_t)(1u << (k < 8 ? k : 14 - k));
}

/* called every 10 ms */
static void bar_update(uint32_t now)
{
  if ((int32_t)(bar_test_until - now) > 0)  { bar_write(bar_chase(now)); return; }
  if ((int32_t)(bar_hold_until - now) > 0)  { bar_write(bar_hold_v); return; }
  if (!bar_on || !sensor_ok || desk_empty)  { bar_write(0); return; }   /* v8: desk empty = dark */
  if ((int32_t)(bar_party_until - now) > 0) { bar_write(bar_chase(now)); return; }
  if (mode != MODE_HOME || learning || state == ST_PAUSE || sit_limit_ms() == 0) { bar_write(0); return; }

  if (sit_alert) {                                  /* stand-up task progress */
    uint32_t s = task_steps < p_walk ? task_steps : p_walk;
    uint32_t t = task_twists < p_twist ? task_twists : p_twist;
    uint32_t n;
    if (p_twist == 0) n = s * 8 / (p_walk ? p_walk : 1);
    else              n = s * 6 / (p_walk ? p_walk : 1) + t * 2 / p_twist;   /* 6 LEDs walk, 2 LEDs twist */
    if (n > 8) n = 8;
    uint8_t v = bar_fill(n);
    if ((now / 250) % 2) v = 0xFF;                  /* LEDs still to go blink fast */
    bar_write(v);
    return;
  }

  uint32_t total = sit_limit_ms();                  /* sitting timer: 8 parts */
  uint32_t n = (uint32_t)((uint64_t)sit_ms * 8 / total);
  if (n > 7) n = 7;
  uint8_t v = bar_fill(n);
  if (!away && (now / 700) % 2) v |= (uint8_t)(1u << n);   /* the LED filling now blinks slowly */
  bar_write(v);
}

/* ===================== v8: LCD2004 (20x4) with PCF8574 I2C backpack = sitting countdown =====================
 * The LCD needs 5 V, and its backpack pulls SDA/SCL up to 5 V. The MPU6050 and the OLED must NOT see
 * 5 V, so the LCD gets its OWN little I2C bus, bit-banged on D8 (PA9) = SCL and D2 (PA10) = SDA.
 * Those two pins are 5 V tolerant (FT). They are open-drain: we only pull LOW, the backpack pulls HIGH.
 * (PA9/PA10 were the HC-05 pins; Bluetooth is off now: USE_BT 0.)
 * PCF8574 bits: P0 RS, P1 RW, P2 E, P3 backlight, P4..P7 = LCD D4..D7 (the usual backpack wiring).
 * Only characters that changed are sent, at most LCD_CHARS_PER_TICK per 10 ms, so the loop never waits long. */
#define LCD_PIN_D8    GPIO_PIN_9      /* D8 = PA9  (SCL normally) */
#define LCD_PIN_D2    GPIO_PIN_10     /* D2 = PA10 (SDA normally) */
static uint16_t LCD_SCL_PIN = LCD_PIN_D8; /* swapped automatically if the two wires are crossed */
static uint16_t LCD_SDA_PIN = LCD_PIN_D2;
#define LCD_CHARS_PER_TICK 4
static uint8_t lcd_cols = 20, lcd_rows = 4;   /* LCD2004 by default; UART "lcd 1602" / "lcd 2004" switches */
#define LCD_COLS      lcd_cols
#define LCD_ROWS      lcd_rows
static uint8_t lcd_err = 0;                   /* a write was not answered: set the LCD up again */
static uint8_t lcd_addr = 0;            /* 7-bit address, 0 = no LCD */
static uint8_t lcd_bl_on = 1;           /* backlight wanted on */
/* two kinds of I2C backpack:
 *  map 0 (most common, address 0x27/0x3F): P0 RS, P1 RW, P2 E, P3 backlight(1=on), P4..P7 = D4..D7
 *  map 1 (mjkdz "LCM1602 IIC", address 0x20): P0..P3 = D4..D7, P4 E, P5 RW, P6 RS, P7 backlight(0=on) */
static uint8_t lcd_map = 0, lcd_map_forced = 0;
static char    lcd_want[4][20], lcd_have[4][20];
static uint8_t lcd_on = 1;              /* "lcd off" command */

/* about 40 kHz: slow on purpose, so long Dupont wires and the weak 5 V pull-ups have time to rise */
static void li_scl(uint8_t v) { if (v) GPIOA->BSRR = LCD_SCL_PIN; else GPIOA->BRR = LCD_SCL_PIN; us_delay(12); }
static void li_sda(uint8_t v) { if (v) GPIOA->BSRR = LCD_SDA_PIN; else GPIOA->BRR = LCD_SDA_PIN; us_delay(4); }  /* data settles before SCL goes up */
static void li_start(void) { li_sda(1); li_scl(1); li_sda(0); us_delay(8); li_scl(0); }
static void li_stop(void)  { li_sda(0); li_scl(1); li_sda(1); us_delay(12); }
static uint8_t li_byte(uint8_t b)       /* returns 1 if the chip answered (ACK) */
{
  for (int i = 7; i >= 0; i--) { li_sda((b >> i) & 1); li_scl(1); li_scl(0); }
  li_sda(1); li_scl(1);
  uint8_t ack = !(GPIOA->IDR & LCD_SDA_PIN);
  li_scl(0);
  return ack;
}
static uint8_t pcf_read(uint8_t addr)           /* read the 8 port pins */
{
  uint8_t b = 0;
  li_start();
  li_byte((uint8_t)((addr << 1) | 1));
  li_sda(1);
  for (int i = 7; i >= 0; i--) { li_scl(1); if (GPIOA->IDR & LCD_SDA_PIN) b |= (uint8_t)(1u << i); li_scl(0); }
  li_sda(1); li_scl(1); li_scl(0);                /* NACK: no more bytes */
  li_stop();
  return b;
}
static uint8_t pcf_write(uint8_t addr, uint8_t v)
{
  li_start();
  uint8_t ok = li_byte((uint8_t)(addr << 1));
  if (ok) ok = li_byte(v);
  li_stop();
  return ok;
}

static uint8_t lcd_blbits(void)
{
  if (lcd_map == 0) return lcd_bl_on ? 0x08 : 0x00;
  return lcd_bl_on ? 0x00 : 0x80;
}
static void lcd_nib(uint8_t n, uint8_t rs)      /* n = high 4 bits already in place */
{
  uint8_t d = (uint8_t)(n >> 4), v, e;
  if (lcd_map == 0) { v = (uint8_t)((d << 4) | (rs ? 0x01 : 0)); e = 0x04; }
  else              { v = (uint8_t)(d | (rs ? 0x40 : 0));        e = 0x10; }
  v |= lcd_blbits();
  for (uint8_t k = 0; k < 3; k++) {                /* retry: a lost E pulse would shift every later nibble */
    if (pcf_write(lcd_addr, v)) break;
    if (k == 2) lcd_err = 1;
  }
  if (!pcf_write(lcd_addr, v | e)) lcd_err = 1;   /* E high */
  us_delay(2);
  if (!pcf_write(lcd_addr, v)) lcd_err = 1;       /* E low: LCD takes the 4 bits */
  us_delay(50);                                   /* HD44780 needs ~40 us per byte */
}
static void lcd_send(uint8_t b, uint8_t rs) { lcd_nib(b & 0xF0, rs); lcd_nib((uint8_t)(b << 4), rs); }
static void lcd_cmd(uint8_t c) { lcd_send(c, 0); if (c < 4) HAL_Delay(2); }
static uint8_t lcd_rd_nib(void)                  /* one nibble of the LCD data register, in the high 4 bits */
{
  uint8_t base, e, v;
  if (lcd_map == 0) { base = (uint8_t)(0xF0 | 0x02 | 0x01 | lcd_blbits()); e = 0x04; }   /* D4-7 high = input, RW, RS */
  else              { base = (uint8_t)(0x0F | 0x20 | 0x40 | lcd_blbits()); e = 0x10; }
  pcf_write(lcd_addr, base);
  pcf_write(lcd_addr, base | e);
  v = pcf_read(lcd_addr);
  pcf_write(lcd_addr, base);
  return lcd_map == 0 ? (uint8_t)(v & 0xF0) : (uint8_t)((v & 0x0F) << 4);
}
static uint8_t lcd_check(void)                   /* write 'Z' then read it back: 1 = wiring map is right */
{
  lcd_send(0x80, 0); HAL_Delay(1);
  lcd_send('Z', 1);  HAL_Delay(1);
  lcd_send(0x80, 0); HAL_Delay(1);
  uint8_t hi = lcd_rd_nib(), lo = lcd_rd_nib();
  pcf_write(lcd_addr, lcd_blbits());               /* back to write mode */
  lcd_send(0x01, 0); HAL_Delay(2);
  return (uint8_t)(hi | (lo >> 4)) == 'Z';
}
static void lcd_goto(uint8_t col, uint8_t row) { static const uint8_t off[4] = { 0x00, 0x40, 0x14, 0x54 }; lcd_cmd((uint8_t)(0x80 | (off[row] + col))); }

static void lcd_setup(void);
static uint8_t lcd_check(void);
static uint8_t lcd_scan(uint8_t *hits)
{
  uint8_t first = 0; *hits = 0;
  for (uint8_t a = 0x20; a <= 0x3F; a++) {        /* PCF8574 0x20-0x27, PCF8574A 0x38-0x3F */
    if (a == 0x28) a = 0x38;
    if (pcf_write(a, lcd_map == 0 ? 0x00 : 0x80)) { if (!first) first = a; (*hits)++; }
  }
  return first;
}
static uint8_t lcd_quiet = 0;                  /* 1 = background re-try: no messages */
static void lcd_say(const char *m) { if (!lcd_quiet) uart_puts(m); }
/* wire check: with only a weak internal pull-DOWN, a pin reads HIGH only if the
   LCD backpack pull-up resistor (to 5V) is really connected to it */
static void lcd_wire_check(void)
{
  GPIO_InitTypeDef g = {0};
  char msg[96];
  g.Pin = LCD_PIN_D8 | LCD_PIN_D2; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &g);
  us_delay(500);
  uint8_t d8 = (GPIOA->IDR & LCD_PIN_D8) ? 1 : 0, d2 = (GPIOA->IDR & LCD_PIN_D2) ? 1 : 0;
  sprintf(msg, "LCD wire check: D2=%s  D8=%s\r\n", d2 ? "OK" : "NOT CONNECTED", d8 ? "OK" : "NOT CONNECTED");
  lcd_say(msg);
  if (!d2 || !d8)
    lcd_say("  -> that pin does not reach the LCD SDA/SCL (wrong hole, loose wire, or LCD has no 5V)\r\n");
}
static void lcd_init(void)
{
  GPIO_InitTypeDef g = {0};
  char msg[48];
  __HAL_RCC_GPIOA_CLK_ENABLE();
  lcd_wire_check();
  for (uint8_t sw = 0; sw < 2; sw++) {
    LCD_SCL_PIN = sw ? LCD_PIN_D2 : LCD_PIN_D8;
    LCD_SDA_PIN = sw ? LCD_PIN_D8 : LCD_PIN_D2;
    g.Pin = LCD_PIN_D8 | LCD_PIN_D2;
    g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &g);
    GPIOA->BSRR = LCD_PIN_D8 | LCD_PIN_D2;        /* released = high */
    us_delay(200);
    if (!(GPIOA->IDR & LCD_PIN_D2) || !(GPIOA->IDR & LCD_PIN_D8)) {
      lcd_say("ERR LCD wires: D2 or D8 stays LOW (touching GND?)\r\n");
      lcd_addr = 0; return;
    }
    uint8_t hits;
    lcd_addr = lcd_scan(&hits);
    if (lcd_addr && hits > 2) { lcd_say("ERR LCD: every address answers = SDA wire problem\r\n"); lcd_addr = 0; return; }
    if (lcd_addr) {
      if (sw) lcd_say("NOTE LCD: SDA/SCL wires are crossed (SDA on D8, SCL on D2) - works anyway\r\n");
      break;
    }
  }
  if (!lcd_addr) { lcd_say("no LCD (D8 SCL / D2 SDA, VCC 5V): LCD countdown off\r\n"); return; }
  sprintf(msg, "LCD found at 0x%02X (map %u)\r\n", lcd_addr, lcd_map);
  lcd_say(msg);
  HAL_Delay(100);                                 /* LCD needs >40 ms after power-up */
  uint8_t ok = 0;
  for (uint8_t m = 0; m < 2 && !ok; m++) {        /* try both backpack wirings, keep the one that reads back */
    if (lcd_map_forced && m != lcd_map) continue;
    lcd_map = m;
    lcd_setup();
    ok = lcd_check();
  }
  if (!ok) { lcd_map = lcd_map_forced ? lcd_map : 0; lcd_setup(); }
  sprintf(msg, ok ? "LCD set up OK (map %u)\r\n" : "WARN LCD did not answer the read test (map %u)\r\n", lcd_map);
  lcd_say(msg);
}

static void lcd_setup(void)
{
  lcd_nib(0x30, 0); HAL_Delay(5);                 /* wake up 3 times in 8-bit mode ... */
  lcd_nib(0x30, 0); HAL_Delay(1);
  lcd_nib(0x30, 0); HAL_Delay(1);
  lcd_nib(0x20, 0); HAL_Delay(1);                 /* ... then switch to 4-bit */
  lcd_cmd(0x28);                                  /* 4-bit, 2 line (= 4 lines on a 2004), 5x8 */
  lcd_cmd(0x0C);                                  /* display on, no cursor */
  lcd_cmd(0x06);                                  /* cursor moves right */
  static const uint8_t cg[8][8] = {
    {0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10},    /* 0..3: bar pieces, 1..4 columns filled */
    {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18},
    {0x1C,0x1C,0x1C,0x1C,0x1C,0x1C,0x1C,0x1C},
    {0x1E,0x1E,0x1E,0x1E,0x1E,0x1E,0x1E,0x1E},
    {0x0C,0x0C,0x08,0x0E,0x09,0x1F,0x11,0x11},    /* 4: little man sitting on a chair */
    {0x06,0x06,0x0C,0x16,0x04,0x0A,0x11,0x00},    /* 5: walking, frame A */
    {0x06,0x06,0x0C,0x0E,0x14,0x04,0x0A,0x0A},    /* 6: walking, frame B */
    {0x00,0x04,0x15,0x0E,0x1F,0x0E,0x15,0x04} };  /* 7: star */
  lcd_cmd(0x40);
  for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++) lcd_send(cg[i][j], 1);
  lcd_cmd(0x01);                                  /* clear */
  memset(lcd_have, ' ', sizeof(lcd_have));
  memset(lcd_want, ' ', sizeof(lcd_want));
}

static void lcd_bar(uint8_t row, uint32_t part, uint32_t total)  /* LCD_COLS cells x 5 columns */
{
  uint32_t steps = LCD_COLS * 5;
  uint32_t n = total ? (uint32_t)((uint64_t)part * steps / total) : 0;
  if (n > steps) n = steps;
  for (int i = 0; i < LCD_COLS; i++) {
    int c = (int)n - i * 5;
    lcd_want[row][i] = c >= 5 ? (char)0xFF : (c <= 0 ? ' ' : (char)(c - 1));   /* 0xFF = full block */
  }
}

/* LCD layout (20 x 4):
 *   row 0  little man: sits at the end of the bar / walks during the stand-up task / stars when done
 *   row 1  \  thick bar (20 cells x 5 columns = 100 steps)
 *   row 2  /
 *   row 3  one short line: time left, task progress, or why the bar is empty
 * custom characters: 0..3 bar pieces, 4 sitting man, 5/6 walking man, 7 star */
#define LCD_SIT   ((char)4)
#define LCD_WALK1 ((char)5)
#define LCD_WALK2 ((char)6)
#define LCD_STAR  ((char)7)

static void lcd_text(uint8_t row, const char *s)   /* centred, padded to 20 */
{
  int n = (int)strlen(s); if (n > LCD_COLS) n = LCD_COLS;
  int x = (LCD_COLS - n) / 2;
  memset(lcd_want[row], ' ', 20);
  memcpy(&lcd_want[row][x], s, (size_t)n);
}

/* bar (percent 0..100) with a little man standing right after its tip */
static void lcd_bar_man(uint8_t row, uint32_t pc, char man)
{
  lcd_bar(row, pc, 100);
  uint32_t cell = pc * LCD_COLS / 100;
  if (cell > (uint32_t)(LCD_COLS - 1)) cell = (uint32_t)(LCD_COLS - 1);
  lcd_want[row][cell] = man;
}

static void lcd_build(uint32_t now)
{
  char t[32];
  uint32_t lim = sit_limit_ms();
  const uint8_t big = LCD_ROWS >= 4;               /* 20x4: man row + 2 bar rows + text; 16x2: bar+man / text */
  const uint8_t br  = big ? 1 : 0;                  /* first bar row */
  const uint8_t tr  = big ? 3 : 1;                  /* text row      */
  memset(lcd_want, ' ', sizeof(lcd_want));

  if ((int32_t)(bar_party_until - now) > 0) {      /* task done: stars / flashing bar */
    if (big) for (int i = 0; i < LCD_COLS; i++) if ((i + now / 200) % 3 == 0) lcd_want[0][i] = LCD_STAR;
    if (big) { lcd_bar(1, (now / 400) % 2 ? 100 : 0, 100); lcd_bar(2, (now / 400) % 2 ? 100 : 0, 100); }
    else for (int i = 0; i < LCD_COLS; i++) lcd_want[0][i] = ((i + now / 300) % 2) ? LCD_STAR : ' ';
    lcd_text(tr, "WELL DONE!");
    return;
  }

  /* empty bar: say WHY, with a small "..." so you can see it is alive */
  const char *why = 0;
  if (!sensor_ok)                         why = "NO MPU6050";
  else if (desk_empty)                    why = "DESK EMPTY";
  else if (learning)                      why = "LEARNING";
  else if (state == ST_PAUSE)             why = "PAUSED";
  else if (mode != MODE_HOME)             why = "CLASS MODE";
  else if (lim == 0)                      why = "SIT TIMER OFF";
  if (why) {
    if (learning) { sprintf(t, "LEARNING %lus", (LEARN_MS - (now - learn_start) + 999) / 1000); why = t; }
    static const char *dots[4] = { "", ".", "..", "..." };
    lcd_text(big ? 1 : 0, why);
    lcd_text(big ? 2 : 1, dots[(now / 500) % 4]);
    return;
  }

  if (sit_alert) {                                  /* stand-up task: progress + walking man */
    uint32_t s = task_steps < p_walk ? task_steps : p_walk;
    uint32_t w = task_twists < p_twist ? task_twists : p_twist;
    uint32_t pc = p_twist ? s * 50 / (p_walk ? p_walk : 1) + w * 50 / p_twist : s * 100 / (p_walk ? p_walk : 1);
    char man = ((now / 300) % 2) ? LCD_WALK1 : LCD_WALK2;
    if (big) { lcd_want[0][(now / 300) % LCD_COLS] = man; lcd_bar(1, pc, 100); lcd_bar(2, pc, 100); }
    else lcd_bar_man(0, pc, man);
    sprintf(t, big ? "WALK %lu/%lu TWIST %lu/%lu" : "WALK %lu/%lu T %lu/%lu", s, p_walk, w, p_twist);
    lcd_text(tr, t);
    return;
  }

  /* sitting countdown: bar fills, the man sits at the end of it */
  uint32_t pc = lim ? (uint32_t)((uint64_t)sit_ms * 100 / lim) : 0;
  if (pc > 100) pc = 100;
  char man = (away && (now / 400) % 2) ? LCD_WALK1 : LCD_SIT;
  if (big) {
    lcd_bar(1, pc, 100); lcd_bar(2, pc, 100);
    uint32_t cell = pc * LCD_COLS / 100; if (cell > (uint32_t)(LCD_COLS - 1)) cell = (uint32_t)(LCD_COLS - 1);
    lcd_want[0][cell] = man;
  } else lcd_bar_man(0, pc, man);
  uint32_t left = sit_ms >= lim ? 0 : (lim - sit_ms + 999) / 1000;
  if (away)            sprintf(t, "WALKING-PAUSED");
  else if (left >= 60) sprintf(t, "STAND UP %lu:%02lu", left / 60, left % 60);
  else                 sprintf(t, "STAND UP IN %lus", left);
  lcd_text(tr, t);
  (void)br;
}

static void lcd_task(uint32_t now)               /* every 10 ms */
{
  static uint32_t last = 0, last_probe = 0;
  static uint8_t r = 0, c = 0;
  if (!lcd_addr) {                                /* not found (yet): look for it again every 5 s */
    if (now - last_probe >= 5000) {
      last_probe = now;
      lcd_quiet = 1; lcd_init(); lcd_quiet = 0;
      if (lcd_addr) {
        char m[48]; sprintf(m, "LCD connected at 0x%02X\r\n", lcd_addr); uart_puts(m);
        r = 0; c = 0;
      }
    }
    return;
  }
  uint8_t want_bl = (lcd_on && !(desk_empty && oled_off)) ? 1 : 0;   /* desk empty: backlight off */
  if (want_bl != lcd_bl_on) { lcd_bl_on = want_bl; pcf_write(lcd_addr, lcd_blbits()); }
  if (now - last >= 125) { last = now; lcd_build(now); }
  static uint32_t last_full = 0, last_fix = 0;
  if (lcd_err && now - last_fix >= 2000) {        /* garbage on screen? start the LCD again (max every 2 s) */
    last_fix = now; lcd_err = 0;
    if (!pcf_write(lcd_addr, lcd_blbits())) {     /* LCD does not answer at all: wire came loose */
      uart_puts("WARN LCD lost (loose wire?) - will keep looking for it\r\n");
      lcd_addr = 0; last_probe = now; return;
    }
    lcd_setup(); lcd_err = 0;
  }
  if (now - last_full >= 3000) {                  /* every 3 s rewrite every cell, so a glitch heals itself */
    last_full = now; memset(lcd_have, 0xFF, sizeof(lcd_have));
  }
  uint8_t sent = 0, scanned = 0;
  while (sent < LCD_CHARS_PER_TICK && scanned < LCD_COLS * LCD_ROWS) {   /* send only changed characters */
    if (lcd_want[r][c] != lcd_have[r][c]) {
      lcd_goto(c, r);                             /* always set the position: no drifting text */
      lcd_send((uint8_t)lcd_want[r][c], 1);
      lcd_have[r][c] = lcd_want[r][c];
      sent++;
    }
    if (++c >= LCD_COLS) { c = 0; r = (uint8_t)((r + 1) % LCD_ROWS); }
    scanned++;
  }
  if (r >= LCD_ROWS) r = 0;
}

/* ===================== step counter / leave-seat / sitting timer (every 10 ms) ===================== */
static void step_detect(uint32_t now)
{
  am_f += 0.3f * (acc_mag - am_f);               /* light smoothing of |a| */
  if (step_armed && am_f > STEP_HI_G) {          /* top of a bounce */
    step_armed = 0;
    if (now - last_step_t >= STEP_MIN_MS) {
      if (now - last_step_t > STEP_GAP_MS) walk_steps = 0;   /* a new walk starts */
      walk_steps++; steps_total++;
      last_step_t = now;
      if (sit_alert) task_steps++;
    }
  } else if (!step_armed && am_f < STEP_LO_G) {
    step_armed = 1;                              /* came down again: ready for the next step */
  }
  if (walk_steps && now - last_step_t > STEP_GAP_MS) walk_steps = 0;
}

/* waist twist: the leaky yaw angle has to swing past +25 deg and -25 deg */
static void twist_detect(void)
{
  if (!sit_alert) { twist_side = 0; return; }
  if (yaw > TWIST_DEG && twist_side != 1)        { if (twist_side == -1) twist_half++; twist_side = 1; }
  else if (yaw < -TWIST_DEG && twist_side != -1) { if (twist_side ==  1) twist_half++; twist_side = -1; }
  task_twists = (twist_half + 1) / 2;            /* R-L = 1, R-L-R-L = 2, R-L-R-L-R-L = 3 */
}

static void sit_reset(const char *why)
{
  char msg[64];
  if (sit_alert || sit_ms > 60000UL) {
    sprintf(msg, "EVT t=%lu SIT_RESET %s after %lus\r\n", HAL_GetTick(), why, sit_ms / 1000);
    uart_puts(msg);
  }
  sit_ms = 0; sit_alert = 0;
  task_steps = 0; task_twists = 0; twist_half = 0; twist_side = 0;
}

/* leave-seat auto pause: walking = away, then still again = back in the chair */
#define SIT_BEEP_STILL_MS 10000UL  /* stand-up reminder: beep stops while you move, starts again after 10 s without moving */
#define AWAY_ENABLE 0   /* 1 = walking 8 steps pauses the sit timer (leave-seat detection), 0 = off */
static void away_step(uint32_t now)
{
  char msg[64];
  if (move_dps < STILL_DPS) still_ms += 10; else still_ms = 0;
  if (!AWAY_ENABLE) { away = 0; return; }        /* leave-seat detection switched off */
  if (!away) {
    if (walk_steps >= AWAY_STEPS) {
      away = 1; away_start = now; away_count++;
      head_down = 0;
      if (state == ST_TIMING || state == ST_ALERT) set_state(ST_NORMAL, now);  /* no posture alert while walking */
      sprintf(msg, "EVT t=%lu AWAY (left the seat, timers paused)\r\n", now);
      uart_puts(msg);
    }
  } else if (now - last_step_t >= BACK_NOSTEP_MS && still_ms >= BACK_STILL_MS) {
    uint32_t t = now - away_start;
    away = 0;
    sprintf(msg, "EVT t=%lu BACK after %lus\r\n", now, t / 1000);
    uart_puts(msg);
    if (t >= BREAK_MS && !sit_alert) sit_reset("break");   /* 1 min away = real break */
  }
}

/* v8: desk-empty detection with PIR + MPU6050 together.
 * A PIR only sees MOVEMENT, so a person reading quietly can look "gone" for a while.
 * That is why we also need the back sensor to be still: desk empty = no PIR movement for
 * pir_wait_min minutes AND the body sensor did not turn faster than 20 deg/s in that time.
 * (If you walk away wearing the sensor, the step counter already catches it: away_step.)
 * Any PIR movement, any body movement or back on the backrest (IR) = somebody is here again.
 * If the PIR is not wired its output stays low, so the feature only starts after the
 * PIR output was seen HIGH once (pir_alive). */
static void pir_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  g.Pin = PIR_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(PIR_PORT, &g);
}

static void pir_step(uint32_t now)
{
  char msg[80];
  pir_now = HAL_GPIO_ReadPin(PIR_PORT, PIR_PIN) == GPIO_PIN_SET;
  if (pir_now) {
    pir_last = now;
    if (!pir_alive) { pir_alive = 1; uart_puts("PIR: movement seen, desk-empty detection ON\r\n"); }
  }
  if (!pir_on || !pir_alive) { if (desk_empty) pir_last = now; else return; }

  uint32_t wait = pir_wait_min * 60000UL;
  if (!desk_empty) {
    if (!away && state != ST_PAUSE && !learning && !back_on &&   /* back on the backrest = someone is sitting */
        now - pir_last >= wait && still_ms >= wait) {
      desk_empty = 1; desk_start = now; desk_count++; days[0].desk_n++;
      head_down = 0;
      if (state == ST_TIMING || state == ST_ALERT) set_state(ST_NORMAL, now);
      sprintf(msg, "EVT t=%lu DESK_EMPTY (no movement %lu min, paused, screen off)\r\n", now, pir_wait_min);
      uart_puts(msg);
    }
  } else if (pir_now || still_ms == 0 || back_on || !pir_on || away) {   /* PIR, body or backrest = back */
    uint32_t t = now - desk_start + wait;          /* the waiting minutes were empty too */
    desk_empty = 0;
    sprintf(msg, "EVT t=%lu DESK_BACK after about %lus\r\n", now, t / 1000);
    uart_puts(msg);
    if (t >= BREAK_MS && !sit_alert) sit_reset("desk empty");
    welcome_until = now + WELCOME_MS;
    uart_puts("TIP welcome back. If you took the sensor off, put it on and press B1 once to zero.\r\n");
  }
}

static void sit_step(uint32_t now)
{
  if (state == ST_PAUSE || away || desk_empty || learning) return;   /* not sitting / paused: timer stops */
  sit_ms += 10;
  if (mode == MODE_HOME && sit_limit_ms() && !sit_alert && sit_ms >= sit_limit_ms()) {
    char msg[100];
    sit_alert = 1; sit_alert_t = now; sit_alert_count++; days[0].sit_alerts++;
    task_steps = 0; task_twists = 0; twist_half = 0; twist_side = 0;
    sprintf(msg, "EVT t=%lu SIT_ALERT\r\n", now);
    uart_puts(msg);
    sprintf(msg, "WARN stand-up task: walk %lu steps and twist your waist %lu times\r\n", p_walk, p_twist);
    uart_puts(msg);
  }
}

/* the sitting reminder ends ONLY when the sensor saw the task done (the button cannot end it) */
static void task_check(uint32_t now)
{
  static uint32_t last_s = 0, last_t = 0;
  if (!sit_alert) return;
  if (task_steps != last_s || task_twists != last_t) {          /* progress report on UART */
    char msg[64];
    last_s = task_steps; last_t = task_twists;
    sprintf(msg, "TASK steps %lu/%lu twists %lu/%lu\r\n", task_steps, p_walk, task_twists, p_twist);
    uart_puts(msg);
  }
  if (task_steps >= p_walk && task_twists >= p_twist) {
    char msg[48];
    sprintf(msg, "EVT t=%lu TASK_DONE\r\n", now);
    uart_puts(msg);
    uart_puts("OK well done, sitting timer restarts\r\n");
    sit_reset("task");
    ok_beep_until = now + 400;
    bar_party_until = now + 3000;     /* LED bar running light + LCD WELL DONE, 3 s */
  }
}

/* ===================== class / home mode ===================== */
static void set_mode(uint8_t m, uint32_t now)
{
  char msg[80];
  if (learning) { learning = 0; uart_puts("learn cancelled (mode changed)\r\n"); }
  sc_angle[MI(mode)] = p_angle; sc_roll[MI(mode)] = p_roll;   /* keep this scene's limits */
  mode = m;
  p_angle = sc_angle[MI(m)]; p_roll = sc_roll[MI(m)];         /* load the other scene's limits */
  if (m == MODE_CLASS && sit_alert) sit_reset("class mode");
  if (m == MODE_HOME) sit_ms = 0;                  /* home countdown starts fresh: class time does not count */
  if (state != ST_PAUSE) set_state(ST_NORMAL, now);
  splash_until = now + SPLASH_MS;
  sprintf(msg, "OK mode %s (angle=%d roll=%d)\r\n", m == MODE_CLASS ? "class" : "home",
          (int)lroundf(p_angle), (int)lroundf(p_roll));
  uart_puts(msg);
  if (!params_save()) uart_puts("ERR flash write failed\r\n");
  if (!sc_learned[MI(m)]) learn_begin(now);                    /* first time in this scene */
}

/* ===================== UART commands ===================== */
static void print_params(void)
{
  char msg[160], a[12], b[12], c[12], d[12], e[12], g[12], h[12];
  sprintf(msg, "mode=%s angle=%s roll=%s time=%lu filter=%s sit=%lu walk=%lu twist=%lu head=%lu\r\n",
          mode == MODE_CLASS ? "class" : "home",
          f1(a, p_angle), f1(b, p_roll), p_time_s, f1(c, p_alpha), p_sit_min, p_walk, p_twist, p_head);
  uart_puts(msg);
  sprintf(msg, "scene memory: class angle=%s roll=%s %s | home angle=%s roll=%s %s\r\n",
          f1(d, sc_angle[0]), f1(e, sc_roll[0]), sc_learned[0] ? "(learned)" : "(not learned)",
          f1(g, sc_angle[1]), f1(h, sc_roll[1]), sc_learned[1] ? "(learned)" : "(not learned)");
  uart_puts(msg);
}

static void print_help(void)
{
  uart_puts("commands:\r\n"
            "  set angle <1-90>    set roll <1-90>    set time <1-600 s>\r\n"
            "  set filter <0-1>    set sit <0-180 min, 0 = off>\r\n"
            "  mode  mode class  mode home  (or triple-click B1)\r\n"
            "  set walk <5-200 steps>  set twist <0-10>  set head <5-60 deg>  task  neck\r\n"
            "  param  save  defaults  report  reset stats\r\n"
            "  zero  pause  learn  learn stop  stream on/off  dash on/off\r\n"
            "  motor on/off/auto  diag  help\r\n"
            "  quiet on/off (or double-click B1)   page 0-5 / page auto (OLED)\r\n"
            "  clock  clock 2026-12-07 10:30:00\r\n"
            "  bar on/off  bar test  bar 0x0F (LED bar pattern)\r\n"
            "  pir  pir on/off  set pirwait <1-30 min>   ds (DS1302 battery clock)\r\n"
            "  ir  ir on/off (backrest sensor)   lcd on/off  lcd reset  lcd map 0/1  lcd\r\n");
}

static void set_quiet(uint8_t on)
{
  quiet = on;
  uart_puts(on ? "OK quiet mode ON (lights only)\r\n" : "OK quiet mode OFF\r\n");
}

static void handle_cmd(char *s)
{
  char msg[160], a[12];
  float v;
  uint32_t now = HAL_GetTick();

  if (strncmp(s, "set angle ", 10) == 0) {
    v = strtof(s + 10, NULL);
    if (v < 1 || v > 90) { uart_puts("ERR range\r\n"); return; }
    p_angle = v; sprintf(msg, "OK angle=%s\r\n", f1(a, v));
  } else if (strncmp(s, "set roll ", 9) == 0) {
    v = strtof(s + 9, NULL);
    if (v < 1 || v > 90) { uart_puts("ERR range\r\n"); return; }
    p_roll = v; sprintf(msg, "OK roll=%s\r\n", f1(a, v));
  } else if (strncmp(s, "set time ", 9) == 0) {
    long t = strtol(s + 9, NULL, 10);
    if (t < 1 || t > 600) { uart_puts("ERR range\r\n"); return; }
    p_time_s = (uint32_t)t; sprintf(msg, "OK time=%lu\r\n", p_time_s);
  } else if (strncmp(s, "set filter ", 11) == 0) {
    v = strtof(s + 11, NULL);
    if (v <= 0 || v > 1) { uart_puts("ERR range\r\n"); return; }
    p_alpha = v;
    sprintf(msg, "OK filter=%d.%02d\r\n", (int)lroundf(v * 100) / 100, (int)lroundf(v * 100) % 100);
  } else if (strncmp(s, "set sit ", 8) == 0) {
    long t = strtol(s + 8, NULL, 10);
    if (t < 0 || t > 180) { uart_puts("ERR range\r\n"); return; }
    p_sit_min = (uint32_t)t; if (sit_alert) sit_reset("setting");
    sprintf(msg, SIT_DEMO_S ? "OK sit=%lu saved, but SIT_DEMO_S in main.c is on (seconds demo)\r\n"
                            : "OK sit=%lu (home mode only)\r\n", p_sit_min);
  } else if (strncmp(s, "set walk ", 9) == 0) {
    long t = strtol(s + 9, NULL, 10);
    if (t < 5 || t > 200) { uart_puts("ERR range\r\n"); return; }
    p_walk = (uint32_t)t; sprintf(msg, "OK walk=%lu steps\r\n", p_walk);
  } else if (strncmp(s, "set twist ", 10) == 0) {
    long t = strtol(s + 10, NULL, 10);
    if (t < 0 || t > 10) { uart_puts("ERR range\r\n"); return; }
    p_twist = (uint32_t)t; sprintf(msg, "OK twist=%lu\r\n", p_twist);
  } else if (strncmp(s, "set head ", 9) == 0) {
    long t = strtol(s + 9, NULL, 10);
    if (t < 5 || t > 60) { uart_puts("ERR range\r\n"); return; }
    p_head = (uint32_t)t; sprintf(msg, "OK head=%lu deg\r\n", p_head);
  } else if (strcmp(s, "mode") == 0) {
    sprintf(msg, "mode=%s\r\n", mode == MODE_CLASS ? "class" : "home");
  } else if (strcmp(s, "mode class") == 0) {
    set_mode(MODE_CLASS, now); return;
  } else if (strcmp(s, "mode home") == 0) {
    set_mode(MODE_HOME, now); return;
  } else if (strcmp(s, "task") == 0) {
    char a2[12], b2[12];
    sprintf(msg, "sit_alert=%d steps %lu/%lu twists %lu/%lu away=%d walk_now=%lu |a|=%s yaw=%s\r\n",
            sit_alert, task_steps, p_walk, task_twists, p_twist, away, walk_steps,
            f1(a2, am_f * 100.0f), f1(b2, yaw));     /* |a| shown x100: 100 = 1.00 g */
  } else if (strcmp(s, "neck") == 0) {
    neck_ok = neck_init();
    strcpy(msg, neck_ok ? "OK 2nd sensor (head) found at 0x69\r\n"
                        : "ERR no 2nd sensor at 0x69 (AD0 -> 3V3, same SDA/SCL)\r\n");
  } else if (strcmp(s, "param") == 0) {
    print_params(); return;
  } else if (strcmp(s, "save") == 0) {
    strcpy(msg, params_save() ? "OK saved to flash\r\n" : "ERR flash write failed\r\n");
  } else if (strcmp(s, "defaults") == 0) {
    p_angle = 15; p_roll = 15; p_alpha = 0.1f; p_sit_min = SIT_MIN_DEFAULT; p_time_s = 5;
    p_walk = WALK_STEPS_DEF; p_twist = TWIST_DEF; p_head = HEAD_DEG_DEF;
    strcpy(msg, "OK defaults (type save to keep them)\r\n");
  } else if (strcmp(s, "report") == 0) {
    uint32_t use_s = use_ticks / 100, sl_s = slouch_ticks / 100;
    uint32_t pct = use_s ? sl_s * 100 / use_s : 0;
    sprintf(msg, "use=%lus slouch=%lus(%lu%%) alerts=%lu score=%lu sit_alerts=%lu\r\n",
            use_s, sl_s, pct, alert_count, score(), sit_alert_count);
    uart_puts(msg);
    sprintf(msg, "head_down=%lumin (today %lumin, %s) steps=%lu away=%lu times\r\n",
            head_ticks / 6000, days[0].head_s / 60, neck_ok ? "2nd sensor OK" : "no 2nd sensor",
            steps_total, away_count);
  } else if (strcmp(s, "reset stats") == 0) {
    use_ticks = slouch_ticks = alert_count = sit_alert_count = 0;
    head_ticks = steps_total = away_count = 0;
    strcpy(msg, "OK stats cleared\r\n");
  } else if (strcmp(s, "learn") == 0) {
    learn_begin(now); return;
  } else if (strcmp(s, "learn stop") == 0) {
    learning = 0; strcpy(msg, "OK learn stopped, limits unchanged\r\n");
  } else if (strcmp(s, "zero") == 0) {
    zero_pitch = f_pitch; zero_roll = f_roll; zero_neck = neck_f;
    if (state != ST_PAUSE) set_state(ST_NORMAL, now);
    strcpy(msg, "OK zero calibrated\r\n");
  } else if (strcmp(s, "pause") == 0) {
    if (state == ST_PAUSE) set_state(ST_NORMAL, now);
    else { pause_start = now; set_state(ST_PAUSE, now); }
    return;
  } else if (strcmp(s, "stream on") == 0) {
    stream = 1; strcpy(msg, "OK stream on\r\n");
  } else if (strcmp(s, "stream off") == 0) {
    stream = 0; strcpy(msg, "OK stream off\r\n");
  } else if (strcmp(s, "dash on") == 0) {
    dash = 1; stream = 0; strcpy(msg, "OK dash on\r\n");
  } else if (strcmp(s, "dash off") == 0) {
    dash = 0; strcpy(msg, "OK dash off\r\n");
  } else if (strcmp(s, "motor on") == 0) {
    force_out = 1;  strcpy(msg, "OK motor forced ON (100%)\r\n");
  } else if (strcmp(s, "motor off") == 0) {
    force_out = 0;  strcpy(msg, "OK motor forced OFF\r\n");
  } else if (strcmp(s, "motor auto") == 0) {
    force_out = -1; strcpy(msg, "OK motor auto\r\n");
  } else if (strcmp(s, "diag") == 0) {
    sprintf(msg, "TIM3 CEN=%lu CC1E=%lu ARR=%lu CCR1=%lu | PB4 MODE=%lu AF=%lu | gyro_sign p=%d r=%d\r\n",
            TIM3->CR1 & 1UL, TIM3->CCER & 1UL, TIM3->ARR, TIM3->CCR1,
            (GPIOB->MODER >> 8) & 3UL, (GPIOB->AFR[0] >> 16) & 0xFUL,
            corr_p < 0 ? -1 : 1, corr_r < 0 ? -1 : 1);
  } else if (strncmp(s, "clock ", 6) == 0) {
    int y, mo, d, h, mi, se = 0;
    if (sscanf(s + 6, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &se) < 5 ||
        y < 2000 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31 ||
        h < 0 || h > 23 || mi < 0 || mi > 59 || se < 0 || se > 59) { uart_puts("ERR use: clock 2026-12-07 10:30:00\r\n"); return; }
    DateTime_t t = { (uint16_t)y, (uint8_t)mo, (uint8_t)d, (uint8_t)h, (uint8_t)mi, (uint8_t)se };
    rtc_set(&t);
    ds_set(&t);                                  /* v8: battery clock keeps it after unplugging */
    log_sync_date();
    uart_puts("OK ");
    print_clock(); return;
  } else if (strcmp(s, "ir") == 0) {
    sprintf(msg, "IR backrest %s: pin=%s back=%s\r\n", ir_on ? "on" : "off",
            HAL_GPIO_ReadPin(IR_PORT, IR_PIN) == GPIO_PIN_RESET ? "LOW (something near)" : "HIGH (nothing)",
            back_on ? "ON backrest" : "not on backrest");
  } else if (strcmp(s, "lcd") == 0) {
    if (lcd_addr) sprintf(msg, "LCD %ux%u at 0x%02X, %s\r\n", lcd_cols, lcd_rows, lcd_addr, lcd_on ? "on" : "off");
    else strcpy(msg, "no LCD2004 found (D8 SCL, D2 SDA, VCC 5V, GND). Re-plug USB after wiring.\r\n");
  } else if (strcmp(s, "lcd map 0") == 0 || strcmp(s, "lcd map 1") == 0) {
    lcd_map = (uint8_t)(s[8] - '0'); lcd_map_forced = 1; lcd_init();
    sprintf(msg, "OK lcd map %u, set up again\r\n", lcd_map);
  } else if (strcmp(s, "lcd 1602") == 0 || strcmp(s, "lcd 2004") == 0) {
    if (s[4] == '1') { lcd_cols = 16; lcd_rows = 2; } else { lcd_cols = 20; lcd_rows = 4; }
    if (lcd_addr) lcd_setup();
    sprintf(msg, "OK lcd size %ux%u\r\n", lcd_cols, lcd_rows);
  } else if (strcmp(s, "lcd reset") == 0) {
    lcd_init(); strcpy(msg, lcd_addr ? "OK lcd set up again\r\n" : "ERR no LCD2004\r\n");
  } else if (strcmp(s, "lcd on") == 0) {
    lcd_on = 1; strcpy(msg, "OK lcd backlight on\r\n");
  } else if (strcmp(s, "lcd off") == 0) {
    lcd_on = 0; strcpy(msg, "OK lcd backlight off\r\n");
  } else if (strcmp(s, "ir on") == 0) {
    ir_on = 1; strcpy(msg, "OK ir on\r\n");
  } else if (strcmp(s, "ir off") == 0) {
    ir_on = 0; strcpy(msg, "OK ir off (works like v7)\r\n");
  } else if (strcmp(s, "clock") == 0) {
    print_clock(); print_ds(); return;
  } else if (strcmp(s, "ds") == 0) {
    print_ds(); return;
  } else if (strcmp(s, "pir") == 0) {
    sprintf(msg, "PIR %s: wired=%s now=%s desk=%s wait=%lu min, last movement %lus ago, left desk %lu times\r\n",
            pir_on ? "on" : "off", pir_alive ? "yes" : "not seen yet (wave your hand)", pir_now ? "MOVE" : "-",
            desk_empty ? "EMPTY" : "someone", pir_wait_min, (now - pir_last) / 1000, desk_count);
  } else if (strcmp(s, "pir on") == 0) {
    pir_on = 1; pir_last = now; strcpy(msg, "OK pir on\r\n");
  } else if (strcmp(s, "pir off") == 0) {
    pir_on = 0; strcpy(msg, "OK pir off (desk-empty detection off)\r\n");
  } else if (strncmp(s, "set pirwait ", 12) == 0) {
    long t = strtol(s + 12, NULL, 10);
    if (t < 1 || t > 30) { uart_puts("ERR range 1-30\r\n"); return; }
    pir_wait_min = (uint32_t)t; sprintf(msg, "OK pirwait=%lu min\r\n", pir_wait_min);
  } else if (!USE_WEEKLOG && strncmp(s, "week", 4) == 0) {
    strcpy(msg, "week log was removed from this version\r\n");
  } else if (strcmp(s, "week") == 0) {
    print_week(0); return;
  } else if (strcmp(s, "weekdata") == 0) {
    print_week(1); return;
  } else if (strcmp(s, "week save") == 0) {
    strcpy(msg, log_save() ? "OK week log saved\r\n" : "ERR flash write failed\r\n");
  } else if (strcmp(s, "week clear") == 0) {
    uint16_t y = days[0].y; uint8_t mo = days[0].mo, d = days[0].d;
    memset(&lg, 0, sizeof(lg));
    days[0].y = y; days[0].mo = mo; days[0].d = d;
    strcpy(msg, log_save() ? "OK week log cleared\r\n" : "ERR flash write failed\r\n");
  } else if (strcmp(s, "page auto") == 0) {
    page_fixed = -1; strcpy(msg, "OK OLED pages rotate\r\n");
  } else if (strncmp(s, "page ", 5) == 0) {
    long n = strtol(s + 5, NULL, 10);
    if (n < 0 || n >= PAGE_COUNT) { uart_puts("ERR page 0-5 or page auto\r\n"); return; }
    page_fixed = (int8_t)n; sprintf(msg, "OK OLED page %ld\r\n", n);
  } else if (strcmp(s, "bar on") == 0) {
    bar_on = 1; strcpy(msg, "OK LED bar on\r\n");
  } else if (strcmp(s, "bar off") == 0) {
    bar_on = 0; strcpy(msg, "OK LED bar off\r\n");
  } else if (strcmp(s, "bar test") == 0) {
    bar_test_until = HAL_GetTick() + 5000; strcpy(msg, "OK LED bar test 5 s (running light)\r\n");
  } else if (strncmp(s, "bar ", 4) == 0) {           /* bar 0x81 / bar 255: show any pattern 3 s */
    long v = strtol(s + 4, NULL, 0);
    bar_hold_v = (uint8_t)v; bar_hold_until = HAL_GetTick() + 3000;
    sprintf(msg, "OK bar pattern 0x%02X (Q0 = bit 0)\r\n", (unsigned)(v & 0xFF));
  } else if (strcmp(s, "quiet on") == 0) {
    set_quiet(1); return;
  } else if (strcmp(s, "quiet off") == 0) {
    set_quiet(0); return;
  } else if (strcmp(s, "help") == 0) {
    print_help(); return;
  } else if (s[0] == '\0') {
    return;
  } else {
    strcpy(msg, "ERR unknown command (type help)\r\n");
  }
  uart_puts(msg);
}

/* take bytes out of the ring buffer, run a command on each newline */
static void uart_poll(void)
{
  while (rb_tail != rb_head) {
    char c = (char)rb[rb_tail];
    rb_tail = (rb_tail + 1) % RB_SIZE;
    if (c == '\r' || c == '\n') {
      if (line_len == 0) continue;                 /* empty line (or the \n after \r) */
      line[line_len] = '\0';
      usb_puts("\r\n> ");                         /* echo: show what was typed */
      usb_puts(line);
      usb_puts("\r\n");
      handle_cmd(line);
      line_len = 0;
    } else if (c == 8 || c == 127) {               /* backspace */
      if (line_len) line_len--;
    } else if (line_len < sizeof(line) - 1) {
      char e[2] = { c, 0 };
      usb_puts(e);                                 /* echo each key so you see what you type */
      line[line_len++] = c;
    }
  }
}

/* ===================== button ===================== */
static void button_poll(uint32_t now)
{
  __disable_irq();                                     /* read + clear without losing a press */
  uint8_t e = btn_event;
  btn_event = 0;
  __enable_irq();
  if (e == 1) {                                        /* short press: count it, decide later */
    if (click_n < 3) click_n++;
    click_t = now;
    return;
  }
  if (click_n && now - click_t >= DOUBLE_CLICK_MS) {   /* no more clicks came: decide */
    uint8_t n = click_n;
    click_n = 0;
    if (n >= 3) { set_mode(mode == MODE_CLASS ? MODE_HOME : MODE_CLASS, now); return; }
    if (n == 2) { set_quiet(!quiet); return; }
    if (sit_alert) {                                   /* the button can NOT end the sitting reminder */
      char msg[80];
      sprintf(msg, "TASK not done: steps %lu/%lu twists %lu/%lu (stand up!)\r\n",
              task_steps, p_walk, task_twists, p_twist);
      uart_puts(msg);
      return;
    }
    zero_pitch = f_pitch; zero_roll = f_roll; zero_neck = neck_f;   /* single press: calibrate zero */
    uart_puts("OK zero calibrated\r\n");
    if (state != ST_PAUSE) set_state(ST_NORMAL, now);
  } else if (e == 2) {                                 /* long press: pause / resume */
    if (state == ST_PAUSE) set_state(ST_NORMAL, now);
    else { pause_start = now; set_state(ST_PAUSE, now); }
  }
}

/* ===================== interrupt callbacks (HAL calls these by name) ===================== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) tick_flag = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == LPUART1) {
    uint8_t next = (rb_head + 1) % RB_SIZE;
    if (next != rb_tail) { rb[rb_head] = rx_byte; rb_head = next; }  /* drop if full */
    HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == LPUART1) HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1); /* keep listening */
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (pin != GPIO_PIN_13) return;
  uint32_t now = HAL_GetTick();
  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == BTN_DOWN_LEVEL) {
    btn_down_t = now;                                   /* pressed */
  } else {
    uint32_t held = now - btn_down_t;                   /* released */
    if (held >= LONG_PRESS_MS)    btn_event = 2;
    else if (held >= DEBOUNCE_MS) btn_event = 1;        /* shorter = bounce */
  }
}

/* ===================== SSD1306 OLED (128x64, I2C, shares I2C1) ===================== */
#define OLED_USE_SH1106 1      /* 1 = 1.3 inch OLED (SH1106), 0 = 0.96 inch OLED (SSD1306) */
#if OLED_USE_SH1106
#define OLED_COL_OFFSET 2      /* SH1106 RAM is 132 columns wide, screen starts at column 2 */
#else
#define OLED_COL_OFFSET 0
#endif
static uint16_t oled_addr = 0;           /* 0 = no OLED found */
static uint8_t  oled_fb[8][128];         /* 8 pages x 128 columns, bit0 = top */
static uint8_t  oled_page = 8;           /* next page to send, 8 = idle */
static uint32_t oled_last = 0;

/* 5x7 font, ASCII 0x20..0x5A (space to Z). Lower case is shown as upper. */
static const uint8_t font5x7[][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
  {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
  {0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},{0x00,0x1C,0x22,0x41,0x00},
  {0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},
  {0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},
  {0x21,0x41,0x49,0x4D,0x33},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
  {0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},{0x36,0x49,0x49,0x49,0x36},
  {0x46,0x49,0x49,0x29,0x1E},
  {0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},{0x00,0x08,0x14,0x22,0x41},
  {0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
  {0x3E,0x41,0x5D,0x59,0x4E},
  {0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x41,0x51,0x73},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
  {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
  {0x26,0x49,0x49,0x49,0x32},{0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},
  {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
  {0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},
};

static void oled_cmd(const uint8_t *c, uint16_t n)
{
  HAL_I2C_Mem_Write(&hi2c1, oled_addr, 0x00, 1, (uint8_t *)c, n, 20);  /* 0x00 = command */
}

static void oled_init(void)
{
  static const uint8_t init_seq[] = {
    0xAE,             /* display off */
    0xD5, 0x80,       /* clock */
    0xA8, 0x3F,       /* 64 rows */
    0xD3, 0x00,       /* no vertical offset */
    0x40,             /* start line 0 */
#if OLED_USE_SH1106
    0xAD, 0x8B,       /* SH1106: DC-DC converter on */
#else
    0x8D, 0x14,       /* SSD1306: charge pump on (needed on 3.3V modules) */
    0x20, 0x02,       /* SSD1306: page addressing mode */
#endif
    0xA1, 0xC8,       /* flip so text is upright with pins on top */
    0xDA, 0x12,       /* COM pins for 128x64 */
    0x81, 0xCF,       /* contrast */
    0xD9, 0xF1,       /* pre-charge */
    0xDB, 0x40,       /* VCOMH */
    0xA4, 0xA6,       /* show RAM, normal (not inverted) */
    0xAF              /* display on */
  };
  char msg[40];
  oled_addr = 0;
  if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3C << 1, 2, 10) == HAL_OK) oled_addr = 0x3C << 1;
  else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3D << 1, 2, 10) == HAL_OK) oled_addr = 0x3D << 1;
  if (!oled_addr) { uart_puts("WARN OLED not found (0x3C/0x3D)\r\n"); return; }
  sprintf(msg, "OLED found at 0x%02X\r\n", oled_addr >> 1);
  uart_puts(msg);
  oled_cmd(init_seq, sizeof(init_seq));
}

static void fb_clear(void) { memset(oled_fb, 0, sizeof(oled_fb)); }

/* draw text at pixel column x, page row (0..7). scale 1 = 8 px tall, 2 = 16 px */
static void fb_text(uint8_t x, uint8_t row, const char *s, uint8_t scale)
{
  for (; *s; s++) {
    char c = *s;
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c < 0x20 || c > 0x5A) c = '?';
    const uint8_t *g = font5x7[c - 0x20];
    for (uint8_t col = 0; col < 6; col++) {          /* 5 columns + 1 space */
      uint8_t bits = (col < 5) ? g[col] : 0;
      for (uint8_t sx = 0; sx < scale; sx++) {
        uint16_t px = x + col * scale + sx;
        if (px >= 128) return;
        if (scale == 1) {
          oled_fb[row][px] = bits;
        } else {                                     /* stretch 8 bits to 16 */
          uint16_t wide = 0;
          for (uint8_t b = 0; b < 8; b++)
            if (bits & (1 << b)) wide |= (3u << (b * 2));
          oled_fb[row][px] = wide & 0xFF;
          if (row + 1 < 8) oled_fb[row + 1][px] = wide >> 8;
        }
      }
    }
    x += 6 * scale;
  }
}

/* 16x16 Chinese phrases, generated from WenQuanYi Zen Hei. Layout: page 0 bytes (w), then page 1 bytes (w). */
typedef struct { uint8_t w; const uint8_t *d; } ZhText_t;
static const uint8_t zh_good_d[128] = {0x00,0x80,0x60,0x3C,0x64,0x80,0x00,0xFF,0x00,0xC0,0x78,0x3C,0xE0,0x80,0x00,0x00,0x00,0x00,0x8C,0xC8,0x20,0x20,0x30,0x8C,0x8C,0x78,0x48,0x88,0x18,0x08,0x00,0x00,0x00,0x00,0x00,0xFC,0x24,0x24,0x27,0x26,0x24,0x24,0x24,0xFC,0x00,0x00,0x00,0x00,0x00,0x20,0xA0,0xFE,0x26,0xE0,0x60,0x00,0x08,0x08,0x08,0xE8,0x38,0x18,0x08,0x00,0x43,0x41,0x44,0x44,0x44,0x44,0x44,0x7F,0x45,0x44,0x44,0x44,0x44,0x44,0x40,0x00,0x00,0x08,0x09,0x08,0xBB,0xBB,0xEF,0x6B,0x68,0x78,0xD8,0x88,0x89,0x09,0x09,0x08,0x00,0x00,0x00,0xFF,0x41,0x61,0x23,0x05,0x09,0x19,0x2D,0x65,0x46,0xC0,0x80,0x00,0x00,0x84,0x47,0x3C,0x1C,0x37,0x20,0x01,0x01,0x81,0x81,0x7F,0x01,0x01,0x01,0x01};
static const uint8_t zh_watch_d[128] = {0x20,0x62,0x46,0x0C,0x00,0x10,0x10,0x10,0x13,0xF4,0x10,0x10,0x10,0x10,0x00,0x00,0x20,0x20,0x24,0xA4,0xAC,0xBC,0xA6,0xA6,0xA4,0xB4,0xAC,0xA4,0x24,0x20,0x20,0x00,0x00,0xFE,0x52,0xFE,0x52,0x52,0x02,0x3C,0x0C,0xC8,0x0A,0x0E,0x08,0x08,0x18,0x08,0x44,0x44,0x44,0x24,0x24,0x7F,0x00,0x00,0x00,0x7F,0x4C,0x4C,0x44,0x46,0x70,0x00,0x00,0x60,0x3C,0x07,0x40,0x42,0x42,0x42,0x42,0x7F,0x42,0x42,0x42,0x42,0x40,0x00,0xC0,0x60,0x00,0x07,0xF4,0x84,0x84,0x94,0xB4,0x84,0x84,0xC7,0x60,0x60,0x40,0x00,0x30,0x1B,0x3A,0x1F,0x8E,0x8A,0x7E,0x00,0x00,0xFF,0x84,0x82,0x82,0x83,0xC1,0x70,0x00,0x00,0x00,0xFF,0x15,0x15,0x15,0x15,0x15,0x95,0x95,0xFF,0x00,0x00,0x00,0x00};
static const uint8_t zh_alert_d[128] = {0x28,0x2A,0x2E,0x28,0x28,0x00,0x44,0x54,0x54,0x54,0x7F,0x54,0x54,0x44,0x00,0x00,0x00,0x80,0x60,0x3C,0x64,0x80,0x00,0xFF,0x00,0xC0,0x78,0x3C,0xE0,0x80,0x00,0x00,0x00,0x02,0x02,0xC2,0x02,0x02,0x02,0x02,0xFE,0x82,0x82,0x82,0x82,0x82,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xF8,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFD,0x45,0x45,0x45,0xFD,0x00,0x00,0xFF,0x15,0x15,0x15,0x95,0xFF,0x00,0x00,0x00,0x43,0x41,0x44,0x44,0x44,0x44,0x44,0x7F,0x45,0x44,0x44,0x44,0x44,0x44,0x40,0x00,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x37,0x20,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static const uint8_t zh_pause_d[96] = {0x00,0x7C,0x2C,0xFE,0xFE,0x2C,0x7C,0x44,0x00,0xFE,0x10,0x12,0xF2,0xF2,0x12,0x00,0x80,0xC0,0xF0,0x0E,0x00,0x04,0x74,0x54,0x56,0x54,0x54,0x54,0x74,0x04,0x00,0x00,0x00,0xF0,0x10,0x10,0x10,0x10,0x10,0xFE,0x10,0x10,0x10,0x10,0x10,0xF0,0x00,0x00,0x01,0x01,0x01,0xFB,0xAB,0xA9,0xA9,0xA9,0xAB,0xA9,0xA8,0xA8,0xFB,0x03,0x00,0x00,0x01,0x00,0xFF,0x00,0x07,0x01,0x05,0x85,0x85,0xFD,0x05,0x05,0x05,0x05,0x07,0x00,0x00,0x07,0x02,0x02,0x02,0x02,0x02,0xFF,0x02,0x02,0x02,0x02,0x02,0x07,0x00,0x00};
static const uint8_t zh_stand_d[160] = {0x00,0x90,0x90,0x90,0xFE,0x90,0x90,0x00,0xC4,0x44,0x44,0x44,0x7C,0x00,0x00,0x00,0x00,0x08,0x08,0xE8,0xF8,0x88,0x08,0xFE,0x08,0x88,0xF8,0xD8,0x88,0x08,0x00,0x00,0x00,0xF4,0x34,0x34,0xFC,0x34,0x34,0xF0,0x00,0x20,0x20,0xFE,0x20,0x20,0xE0,0x00,0x00,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x00,0x00,0xF4,0x34,0x34,0xFC,0x34,0x34,0xF0,0x00,0x20,0x20,0xFE,0x20,0x20,0xE0,0x00,0x00,0xC0,0x7E,0x20,0x7F,0x44,0xC4,0x80,0x8F,0x90,0x90,0x90,0x90,0x9E,0x00,0x00,0x40,0x42,0x63,0x30,0x18,0x0F,0x07,0xFF,0x07,0x0D,0x18,0x30,0x21,0x60,0x40,0x00,0x00,0x4B,0x69,0x29,0x3F,0x29,0x29,0xAB,0xC0,0x60,0x18,0x07,0x40,0xC0,0x7F,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x4B,0x69,0x29,0x3F,0x29,0x29,0xAB,0xC0,0x60,0x18,0x07,0x40,0xC0,0x7F,0x00};
static const uint8_t zh_cal_d[96] = {0x10,0x10,0xD0,0xFE,0x90,0x10,0x00,0xD0,0xF0,0x12,0x1C,0xB8,0xF0,0x90,0x00,0x00,0x00,0x02,0x02,0xC2,0x02,0x02,0x02,0x02,0xFE,0x82,0x82,0x82,0x82,0x82,0x02,0x00,0x00,0xF0,0x10,0x10,0x10,0x10,0x10,0xFE,0x10,0x10,0x10,0x10,0x10,0xF0,0x00,0x00,0x18,0x0E,0x01,0xFF,0x01,0x83,0xC1,0x40,0x63,0x3E,0x1C,0x27,0x41,0xC1,0x80,0x00,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x00,0x07,0x02,0x02,0x02,0x02,0x02,0xFF,0x02,0x02,0x02,0x02,0x02,0x07,0x00,0x00};
static const uint8_t zh_err_d[160] = {0x00,0x00,0x00,0xF8,0x08,0xC8,0x48,0x48,0xC8,0x08,0x08,0xFE,0x88,0xEE,0x08,0x00,0x00,0x60,0xC2,0x0C,0x08,0x00,0xFE,0x22,0x22,0xFE,0x00,0x00,0xF8,0x00,0xFE,0xFE,0x00,0x80,0x9E,0x92,0x92,0x92,0x9E,0xE0,0x80,0x9E,0xD2,0x92,0x9E,0x80,0x00,0x00,0xC0,0x60,0x78,0xCC,0x4C,0x50,0x00,0x90,0x90,0xFE,0x90,0x90,0xFE,0x90,0x90,0x00,0x28,0x2B,0x2E,0x28,0x28,0x00,0x00,0x9E,0x82,0x82,0x82,0x82,0x82,0x9E,0x00,0x00,0x00,0x08,0x6C,0x37,0x00,0x73,0x81,0x81,0x9B,0xBC,0x86,0x83,0x83,0x6C,0x7E,0x40,0x00,0x80,0xF0,0x1E,0x01,0xC0,0x3F,0x09,0x19,0x7F,0x40,0x00,0x0F,0x80,0xFF,0x7F,0x00,0x0C,0xFC,0x4C,0x4A,0x4B,0xF9,0x00,0xF8,0xF9,0x4A,0x4E,0xFC,0x04,0x04,0x00,0x00,0xD8,0x50,0x7F,0x59,0x2C,0x00,0x00,0xFE,0x52,0x52,0x52,0x52,0xFE,0x00,0x00,0xFD,0x45,0x45,0x45,0xFD,0x00,0x84,0x44,0x64,0x34,0x1F,0x1C,0x24,0x44,0x84,0x00};
static const uint8_t zh_keep_d[160] = {0x28,0x2A,0x2E,0x28,0x28,0x00,0x44,0x54,0x54,0x54,0x7F,0x54,0x54,0x44,0x00,0x00,0x00,0x80,0xC0,0xF0,0x1C,0x00,0x00,0x7C,0x44,0x44,0xC4,0x44,0x44,0x7C,0x00,0x00,0x00,0x10,0x10,0xFE,0x10,0x10,0x40,0x48,0x48,0x48,0x7E,0xC8,0x48,0x48,0x40,0x00,0x00,0x02,0x02,0x02,0x82,0xC2,0x72,0xFE,0x06,0x42,0xC2,0x82,0x02,0x02,0x02,0x00,0x00,0xF4,0x34,0x34,0xFC,0x34,0x34,0xF0,0x00,0x20,0x20,0xFE,0x20,0x20,0xE0,0x00,0xFD,0x45,0x45,0x45,0xFD,0x00,0x00,0xFF,0x15,0x15,0x15,0x95,0xFF,0x00,0x00,0x00,0x00,0x01,0x00,0xFF,0x00,0x42,0x62,0x32,0x1E,0x06,0xFF,0x0E,0x1A,0x32,0x62,0x42,0x06,0x82,0x82,0xFF,0x01,0x01,0x02,0x0E,0x1A,0x82,0x82,0xFF,0x02,0x02,0x02,0x00,0x04,0x06,0x02,0x03,0x01,0x00,0x00,0x7F,0x00,0x00,0x00,0x01,0x03,0x06,0x04,0x00,0x00,0x4B,0x69,0x29,0x3F,0x29,0x29,0xAB,0xC0,0x60,0x18,0x07,0x40,0xC0,0x7F,0x00};
static const uint8_t zh_learn_d[160] = {0x00,0x00,0xF8,0xFC,0x52,0x52,0x90,0xEE,0xEE,0xBA,0x00,0x52,0x52,0xFE,0x00,0x00,0x00,0x82,0xCA,0x52,0x22,0x22,0xFE,0x00,0x82,0x4E,0x3A,0x22,0x02,0xFE,0x00,0x00,0x00,0x80,0x60,0x3C,0x64,0x80,0x00,0xFF,0x00,0xC0,0x78,0x3C,0xE0,0x80,0x00,0x00,0x00,0x00,0x8C,0xC8,0x20,0x20,0x30,0x8C,0x8C,0x78,0x48,0x88,0x18,0x08,0x00,0x00,0x00,0xF0,0x10,0x10,0x10,0x10,0x10,0xFE,0x10,0x10,0x10,0x10,0x10,0xF0,0x00,0x00,0x00,0x03,0x11,0x11,0x13,0x13,0x93,0x93,0xFB,0x1F,0x17,0x17,0x11,0x11,0x13,0x00,0x00,0x00,0x00,0xFE,0x52,0x52,0x52,0x53,0x52,0x52,0x52,0x52,0xFE,0x00,0x00,0x00,0x43,0x41,0x44,0x44,0x44,0x44,0x44,0x7F,0x45,0x44,0x44,0x44,0x44,0x44,0x40,0x00,0x00,0x08,0x09,0x08,0xBB,0xBB,0xEF,0x6B,0x68,0x78,0xD8,0x88,0x89,0x09,0x09,0x08,0x00,0x07,0x02,0x02,0x02,0x02,0x02,0xFF,0x02,0x02,0x02,0x02,0x02,0x07,0x00,0x00};
enum { ZH_GOOD, ZH_WATCH, ZH_ALERT, ZH_PAUSE, ZH_STAND, ZH_CAL, ZH_ERR, ZH_KEEP, ZH_LEARN };
static const ZhText_t zh_txt[] = { {64, zh_good_d}, {64, zh_watch_d}, {64, zh_alert_d}, {48, zh_pause_d}, {80, zh_stand_d}, {48, zh_cal_d}, {80, zh_err_d}, {80, zh_keep_d}, {80, zh_learn_d} };

/* 16x16 single Chinese characters (WenQuanYi Zen Hei Sharp). 32 bytes each: top page, bottom page. */
enum { G_SHI, G_YONG, G_TUO, G_BEI, G_TI, G_XING, G_FEN, G_CI, G_JIN, G_RI, G_TONG, G_JI, G_BEN, G_ZHOU, G_JI2, G_LU, G_YI, G_ZUO, G_HEN, G_BANG, G_JIA, G_YOU, G_YAO, G_ZHENG, G_W1, G_W2, G_W3, G_W4, G_W5, G_W6,
       /* v6 */ G_SHANG, G_KE, G_ZAI, G_HOME, G_MO, G_SHIK, G_BU, G_QING, G_SHENG, G_JIU, G_DI, G_TOU, G_ZHONG, G_ZOU, G_LI, G_ZUO2, G_ZHUAN, G_YAO2,
       /* v8 */ G_HUAN, G_YING, G_HUI, G_LAI, G_AN, G_GUI, G_LING, G_MEI, G_REN, G_XING2, G_DIAN, G_COUNT };
static const uint8_t zh_glyph[G_COUNT][32] = {
  {0x00,0xC0,0x60,0xF8,0x0F,0x00,0xE4,0x24,0x24,0x24,0xFF,0x24,0x24,0xE4,0x04,0x00,0x00,0x00,0x00,0x7F,0x00,0x00,0x45,0x2D,0x39,0x19,0x27,0x21,0x41,0x41,0x40,0x00},  /* G_SHI */
  {0x00,0x00,0x00,0xFE,0x22,0x22,0x22,0x22,0xFE,0x22,0x22,0x22,0x22,0x22,0xFE,0x00,0x00,0x80,0xE0,0x3F,0x02,0x02,0x02,0x02,0xFF,0x02,0x02,0x02,0x82,0x82,0x7F,0x00},  /* G_YONG */
  {0xFE,0x52,0xFE,0x52,0x52,0x02,0x38,0x0C,0xC8,0x0A,0x0A,0x08,0x08,0x18,0x08,0x00,0x13,0x32,0x1B,0x8E,0x8A,0x7E,0x00,0x00,0xFF,0x84,0x82,0x82,0x81,0x81,0x70,0x00},  /* G_TUO */
  {0x44,0x44,0x24,0x24,0x7F,0x00,0x00,0x7F,0x4C,0x4C,0x44,0x46,0x42,0x70,0x00,0x00,0x00,0x00,0xFF,0x15,0x15,0x15,0x15,0x15,0x95,0x95,0x7F,0x00,0x00,0x00,0x00,0x00},  /* G_BEI */
  {0x00,0x10,0x10,0xFF,0x90,0x10,0x80,0xBF,0xC9,0xC9,0xC9,0xC9,0xBF,0x80,0x80,0x00,0x00,0x41,0x41,0x7F,0x00,0x60,0x1C,0x1E,0x30,0x60,0x7F,0x44,0x44,0x44,0x40,0x00},  /* G_TI */
  {0x00,0xE4,0xFC,0x24,0xFC,0x24,0xE4,0x00,0x00,0x7E,0x52,0x52,0xD2,0x52,0x7E,0x00,0x00,0xFF,0x53,0x50,0x53,0x52,0xFF,0x00,0x8C,0x97,0x92,0x92,0xFF,0x92,0x92,0x80},  /* G_XING */
  {0x80,0x80,0x40,0xA0,0x98,0x8E,0x80,0x80,0x80,0x86,0x9C,0xB0,0x60,0xC0,0x80,0x00,0x00,0x00,0x40,0x20,0x30,0x1C,0x07,0x00,0x00,0x40,0x40,0x3F,0x00,0x00,0x00,0x00},  /* G_FEN */
  {0x00,0x04,0x1C,0x90,0x40,0x80,0xF0,0x1F,0x10,0xD0,0x10,0x10,0x70,0x30,0x00,0x00,0x00,0x60,0x3C,0x03,0xC1,0x41,0x20,0x30,0x0C,0x07,0x1C,0x30,0x60,0xC0,0x80,0x00},  /* G_CI */
  {0x00,0x00,0x80,0x80,0xC0,0x60,0xD8,0x8E,0x0C,0x30,0x60,0x40,0x80,0x80,0x00,0x00,0x00,0x03,0x01,0x04,0x04,0x04,0x04,0x05,0xC5,0x64,0x1C,0x0C,0x00,0x01,0x01,0x00},  /* G_JIN */
  {0x00,0x00,0x00,0xFE,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0xFE,0x00,0x00,0x00,0x00,0x00,0xFF,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0xFF,0x00,0x00},  /* G_RI */
  {0x00,0x20,0x38,0xAE,0x62,0x90,0x00,0x08,0xC8,0x3A,0x0E,0x8C,0xE8,0xC8,0x08,0x00,0x00,0x76,0x13,0x12,0x32,0x8B,0x92,0x41,0x31,0x1F,0x01,0xFF,0x80,0x80,0x81,0xE0},  /* G_TONG */
  {0x00,0x94,0x95,0x97,0x94,0x94,0x04,0x20,0x20,0x20,0x20,0xFF,0x20,0x20,0x20,0x20,0x00,0x7E,0x22,0x22,0x22,0x7E,0x00,0x00,0x00,0x00,0x00,0x7F,0x00,0x00,0x00,0x00},  /* G_JI */
  {0x08,0x08,0x08,0x88,0x68,0x38,0xFF,0x18,0x68,0x88,0x08,0x08,0x08,0x00,0x00,0x00,0x0C,0x06,0x03,0x05,0x04,0x04,0x7F,0x04,0x04,0x04,0x03,0x06,0x04,0x04,0x00,0x00},  /* G_BEN */
  {0x40,0x44,0x4C,0xC8,0x00,0x00,0xFE,0x92,0x92,0xFE,0x92,0x92,0x82,0xFE,0x00,0x00,0x00,0x60,0x20,0x1F,0x20,0x30,0x4F,0x40,0x5F,0x49,0x5F,0x5F,0x70,0x5F,0x40,0x00},  /* G_ZHOU */
  {0x00,0x20,0x58,0xCE,0x60,0x30,0x00,0x00,0x84,0x84,0x84,0x84,0x84,0xFC,0x00,0x00,0x80,0xE6,0x07,0x75,0x45,0x13,0x24,0x00,0xFF,0x80,0x80,0x80,0x80,0x81,0xC0,0x60},  /* G_JI2 */
  {0x00,0x60,0x70,0xCC,0x58,0x70,0x00,0xA0,0xBC,0xA8,0xA8,0x68,0x98,0x80,0x00,0x00,0x00,0x9D,0x51,0x7F,0x5D,0x25,0x20,0x23,0x16,0x88,0xFF,0x0C,0x12,0x21,0x20,0x00},  /* G_LU */
  {0x00,0x00,0xE2,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0xFE,0x00,0x00,0x00,0x00,0x00,0xFF,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0xC0,0x78,0x00},  /* G_YI */
  {0x80,0x60,0x3C,0x64,0xC0,0x00,0xFF,0x00,0xE0,0x38,0x3C,0xC0,0x80,0x00,0x00,0x00,0x41,0x44,0x44,0x44,0x44,0x44,0x7F,0x45,0x44,0x44,0x44,0x44,0x40,0x40,0x00,0x00},  /* G_ZUO */
  {0x00,0x20,0x18,0x8C,0xC6,0x00,0x00,0xFE,0x22,0x22,0x22,0x22,0x22,0xFE,0x00,0x00,0x04,0x06,0x03,0xFF,0x00,0x00,0x00,0xFF,0x81,0x43,0x4F,0x39,0x69,0xCD,0x86,0x80},  /* G_HEN */
  {0x00,0x00,0xE0,0xFE,0xE0,0x40,0x48,0x68,0xE8,0x7E,0xE8,0xE8,0x48,0x48,0x40,0x00,0x08,0x0E,0x03,0xFF,0x01,0x05,0x16,0x17,0x15,0xFF,0x14,0x15,0x17,0x16,0x04,0x00},  /* G_BANG */
  {0x00,0x10,0x10,0x10,0xFE,0x10,0x10,0xF0,0x00,0x00,0xF0,0x10,0x10,0x10,0xF0,0x00,0x00,0x40,0x70,0x1C,0x03,0x40,0x40,0x3F,0x00,0x00,0x3F,0x20,0x20,0x20,0x3F,0x00},  /* G_JIA */
  {0x00,0x10,0x23,0x86,0x44,0x00,0xF0,0x10,0x10,0x10,0xFF,0x10,0x10,0x10,0xF0,0x00,0x00,0x40,0x78,0x07,0x00,0x00,0x7F,0x21,0x21,0x21,0x3F,0x21,0x21,0x21,0x7F,0x00},  /* G_YOU */
  {0x00,0x02,0x02,0xF2,0x92,0x92,0xFE,0x92,0x92,0xFE,0x92,0x92,0xF2,0x02,0x02,0x00,0x00,0x02,0x82,0x82,0x8A,0x5E,0x53,0x33,0x32,0x3A,0x46,0x42,0x82,0x82,0x02,0x00},  /* G_YAO */
  {0x00,0x02,0x02,0xC2,0x02,0x02,0x02,0x02,0xFE,0x82,0x82,0x82,0x82,0x82,0x02,0x00,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x40,0x40,0x40},  /* G_ZHENG */
  {0x00,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},  /* G_W1 */
  {0x00,0x00,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x00,0x00,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x20,0x00},  /* G_W2 */
  {0x00,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x04,0x00,0x00,0x00,0x40,0x40,0x41,0x41,0x41,0x41,0x41,0x41,0x41,0x41,0x41,0x41,0x40,0x40,0x00},  /* G_W3 */
  {0x00,0x00,0xFC,0x04,0x04,0x04,0xFC,0x04,0x04,0xFC,0x04,0x04,0x04,0xFC,0x00,0x00,0x00,0x00,0xFF,0x28,0x24,0x26,0x23,0x20,0x20,0x27,0x24,0x24,0x24,0xFF,0x00,0x00},  /* G_W4 */
  {0x02,0x42,0x42,0x42,0xC2,0xFE,0x42,0x42,0x42,0xC2,0x02,0x02,0x02,0x00,0x00,0x00,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x00,0x00},  /* G_W5 */
  {0x00,0x10,0x10,0x10,0x10,0xD0,0x51,0x17,0x14,0x90,0x90,0x10,0x10,0x10,0x10,0x00,0x40,0x60,0x30,0x18,0x06,0x03,0x00,0x00,0x00,0x00,0x03,0x06,0x1C,0x30,0x60,0x00},  /* G_W6 */
  {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFE,0x80,0x80,0x80,0x80,0x80,0x00,0x00,0x00,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x7F,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x00},  /* G_SHANG  */
  {0x95,0x97,0x94,0x94,0x00,0x3F,0x49,0x49,0xFF,0x49,0x49,0x49,0x3F,0x00,0x00,0x00,0x22,0x22,0x22,0x7E,0x20,0x11,0x09,0x07,0x7F,0x07,0x0D,0x09,0x11,0x11,0x00,0x00},  /* G_KE  */
  {0x00,0x08,0x08,0x88,0xC8,0x38,0x1C,0x0F,0x08,0x08,0xE8,0x08,0x08,0x08,0x08,0x00,0x00,0x06,0x03,0x01,0x7F,0x00,0x21,0x21,0x21,0x21,0x3F,0x21,0x21,0x21,0x21,0x20},  /* G_ZAI  */
  {0x00,0x1C,0x04,0x24,0x24,0xA4,0xE4,0xE7,0xA6,0x24,0x24,0x24,0xA4,0x84,0x1C,0x00,0x00,0xD2,0x5A,0x4B,0x2D,0x24,0x12,0x8B,0xCD,0x3E,0x02,0x0D,0x31,0x60,0x40,0x00},  /* G_HOME  */
  {0x00,0x10,0xD0,0xFF,0xD0,0x90,0x04,0xE4,0x5F,0x64,0x64,0x64,0x5F,0xE4,0x04,0x04,0x00,0x07,0x01,0x7F,0x00,0x00,0x44,0x25,0x35,0x1D,0x0F,0x0D,0x15,0x25,0x24,0x04},  /* G_MO  */
  {0x00,0x90,0x90,0x90,0x90,0x90,0x90,0x90,0x10,0xFE,0x10,0x16,0x1C,0x10,0x10,0x00,0x20,0x20,0x20,0x20,0x1F,0x10,0x10,0x00,0x08,0x01,0x0E,0x18,0x20,0x40,0x70,0x00},  /* G_SHIK  */
  {0x00,0x40,0x40,0x40,0x7C,0x40,0x40,0x40,0xFF,0x48,0x48,0x48,0x48,0x48,0x40,0x00,0x00,0x18,0x48,0x46,0x43,0x41,0x20,0x20,0x2F,0x10,0x18,0x08,0x06,0x03,0x00,0x00},  /* G_BU  */
  {0x00,0xF4,0x54,0xFF,0x54,0xF4,0x04,0x21,0x79,0xCD,0x31,0xF9,0x81,0x71,0xC9,0x00,0x00,0x0B,0x0A,0xFF,0x0A,0x0B,0x48,0x40,0x44,0x44,0x44,0x7C,0x44,0x44,0x40,0x40},  /* G_QING  */
  {0x00,0xF5,0x35,0x35,0x37,0x35,0x75,0x48,0x48,0x6F,0x39,0x39,0x6B,0x44,0x44,0x00,0x00,0x21,0x21,0x21,0x3F,0x35,0x35,0x35,0x35,0x35,0x7F,0x11,0x11,0x11,0x10,0x00},  /* G_SHENG  */
  {0x00,0x80,0xC0,0x60,0x18,0x0E,0x0B,0x08,0xC8,0x78,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x30,0x10,0x18,0x0C,0x06,0x03,0x03,0x06,0x0C,0x18,0x30,0x20,0x60,0x00},  /* G_JIU  */
  {0x00,0xC0,0x60,0xF8,0x07,0x00,0xFC,0x44,0x44,0x44,0xFC,0x42,0x42,0x42,0x40,0x00,0x00,0x00,0x00,0x7F,0x00,0x00,0x7F,0x30,0x10,0x18,0x61,0x0E,0x18,0x20,0x78,0x00},  /* G_DI  */
  {0x00,0x05,0x7D,0x45,0x45,0x45,0x7D,0x00,0x01,0xFD,0x45,0x47,0x47,0x45,0xFD,0x01,0x00,0x11,0x13,0x10,0x0C,0x0B,0x04,0x60,0x20,0x17,0x15,0x05,0x05,0x15,0x37,0x20},  /* G_TOU  */
  {0x00,0xF8,0x08,0x08,0x08,0x08,0x08,0xFF,0x08,0x08,0x08,0x08,0x08,0xF8,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x7F,0x01,0x01,0x01,0x01,0x01,0x01,0x00,0x00},  /* G_ZHONG  */
  {0x00,0x40,0x48,0x48,0x48,0x48,0x48,0xFF,0x48,0x48,0x48,0x48,0x48,0x40,0x00,0x00,0x40,0x40,0x30,0x1F,0x18,0x30,0x20,0x7F,0x44,0x44,0x44,0x44,0x44,0x40,0x00,0x00},  /* G_ZOU  */
  {0x00,0x7A,0x62,0x6B,0xD3,0x7E,0x62,0x7A,0x42,0x30,0xFF,0x49,0xFE,0x48,0x48,0x08,0x00,0x7F,0x09,0x0F,0x09,0x0D,0x4D,0x51,0x3F,0x00,0xFF,0x24,0x3F,0x24,0x24,0x20},  /* G_LI  */
  {0x00,0xFC,0x04,0x84,0xE4,0x84,0x06,0xF6,0x04,0x84,0xF4,0x84,0x04,0x00,0x00,0x00,0x70,0x1F,0x42,0x43,0x48,0x49,0x49,0x7F,0x4A,0x4B,0x48,0x49,0x43,0x40,0x00,0x00},  /* G_ZUO2  */
  {0x94,0xFF,0x94,0x94,0xF4,0x00,0xFC,0xAC,0xAC,0xFF,0xAC,0xAC,0xFC,0x00,0x00,0x00,0x0A,0x7F,0x0A,0x0A,0x0B,0x00,0x0A,0x0A,0x1A,0x4B,0x48,0x7F,0x09,0x03,0x00,0x00},  /* G_ZHUAN  */
  {0x00,0x00,0xFE,0x12,0x12,0xFE,0x00,0x7A,0x4A,0xFE,0xCA,0x4A,0x7E,0x4A,0x7A,0x02,0x00,0x60,0x1F,0x01,0x41,0x7F,0x02,0x42,0x62,0x2F,0x32,0x1A,0x3E,0x26,0x22,0x02},  /* G_YAO2  */
  {0x00,0x3A,0xEF,0xBA,0xC2,0xBA,0xAF,0xBA,0x02,0x70,0x1F,0xD0,0x10,0x70,0x10,0x00,0x00,0x03,0x7F,0x2A,0x2A,0x3F,0x2A,0x2A,0x40,0x60,0x1C,0x07,0x18,0x20,0x40,0x00},  /* G_HUAN */
  {0x20,0x22,0x26,0xE4,0x00,0x00,0xFC,0x06,0x02,0xFC,0x04,0x04,0x04,0xFC,0x00,0x00,0x00,0x60,0x20,0x1F,0x20,0x20,0x4F,0x46,0x42,0x5F,0x40,0x40,0x44,0x47,0x40,0x00},  /* G_YING */
  {0x00,0x00,0xFE,0x02,0x02,0xE2,0x22,0x22,0x22,0x22,0xE2,0x02,0x02,0x02,0xFE,0x00,0x00,0x00,0xFF,0x20,0x20,0x27,0x24,0x24,0x24,0x24,0x27,0x20,0x20,0x20,0xFF,0x00},  /* G_HUI */
  {0x00,0x08,0x08,0xC8,0xE8,0x08,0x08,0xFE,0x08,0x88,0x78,0x98,0x08,0x08,0x00,0x00,0x40,0x42,0x63,0x21,0x10,0x0F,0x06,0xFF,0x07,0x09,0x10,0x20,0x63,0x40,0x40,0x00},  /* G_LAI */
  {0x00,0x20,0x20,0xFC,0x20,0xA0,0xB0,0x90,0xF0,0xF0,0x9C,0x90,0x90,0x90,0xB0,0x00,0x02,0x82,0x82,0xFF,0x01,0x40,0x40,0x44,0x6F,0x28,0x18,0x1C,0x33,0x60,0x40,0x00},  /* G_AN */
  {0x00,0xFC,0x56,0x56,0x54,0xDC,0x00,0x80,0xAA,0xAA,0xAA,0xAA,0xAA,0xBE,0x80,0x00,0x40,0x7D,0x41,0x3F,0x45,0x25,0x20,0x01,0x3E,0x02,0xFF,0x02,0x22,0x3E,0x01,0x00},  /* G_GUI */
  {0x00,0x38,0x08,0x6A,0x6A,0x6A,0x0A,0xFE,0x4A,0x6A,0x6A,0x6A,0x6A,0x0A,0x38,0x00,0x00,0x04,0x04,0x04,0x0A,0x2B,0x6B,0x4D,0xA9,0x9A,0x1A,0x0C,0x04,0x04,0x04,0x00},  /* G_LING */
  {0x00,0x10,0x23,0x06,0xC4,0x00,0x60,0xB8,0x8F,0x84,0x84,0xA4,0xA4,0xBC,0x00,0x00,0x00,0x40,0x70,0x0F,0x00,0x40,0x40,0x41,0x27,0x3C,0x18,0x3C,0x63,0x40,0x40,0x40},  /* G_MEI */
  {0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x7E,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x80,0xC0,0x60,0x30,0x0C,0x03,0x00,0x03,0x0C,0x10,0x20,0x40,0xC0,0x00,0x00},  /* G_REN */
  {0x00,0x00,0x30,0x10,0x08,0x84,0x80,0xC0,0xFF,0xA0,0x90,0x96,0x84,0x08,0x10,0x00,0x00,0x03,0x03,0x01,0x01,0xFF,0x54,0x54,0x54,0x54,0x54,0x54,0xFF,0x00,0x00,0x00},  /* G_XING2 */
  {0x00,0x00,0x78,0x08,0xAA,0xAA,0xAA,0x2A,0xFE,0x0A,0xAA,0xAA,0xAA,0x0A,0x78,0x00,0x00,0x00,0x00,0x00,0x3F,0x29,0x29,0x29,0xFF,0xA9,0xA9,0xA9,0xBF,0x80,0xE0,0x00},  /* G_DIAN */
};

/* ---------- pixel drawing helpers (for the icon and the bar) ---------- */
static void fb_px(int x, int y, uint8_t on)
{
  if (x < 0 || x > 127 || y < 0 || y > 63) return;
  if (on) oled_fb[y >> 3][x] |=  (uint8_t)(1u << (y & 7));
  else    oled_fb[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
}

static void fb_line(int x0, int y0, int x1, int y1)
{
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    fb_px(x0, y0, 1);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

static void fb_thick(int x0, int y0, int x1, int y1)   /* 2-pixel wide line */
{
  fb_line(x0, y0, x1, y1);
  fb_line(x0 + 1, y0, x1 + 1, y1);
}

static void fb_circle(int cx, int cy, int r, uint8_t fill)
{
  for (int y = -r; y <= r; y++)
    for (int x = -r; x <= r; x++) {
      int d = x * x + y * y;
      if (fill ? (d <= r * r) : (d <= r * r && d >= (r - 1) * (r - 1))) fb_px(cx + x, cy + y, 1);
    }
}

static void fb_rect(int x0, int y0, int x1, int y1, uint8_t fill)
{
  for (int y = y0; y <= y1; y++)
    for (int x = x0; x <= x1; x++)
      if (fill || y == y0 || y == y1 || x == x0 || x == x1) fb_px(x, y, 1);
}

/* 16 px tall Chinese phrase at pixel column x, page row (uses 2 rows) */
static void fb_zh(uint8_t x, uint8_t row, uint8_t id)
{
  const ZhText_t *t = &zh_txt[id];
  for (uint8_t p = 0; p < 2; p++)
    for (uint8_t i = 0; i < t->w && x + i < 128; i++)
      oled_fb[row + p][x + i] = t->d[p * t->w + i];
}

/* side view of a person on a chair; body leans forward by deg */
static void draw_person(float deg)
{
  if (deg < -10) deg = -10;
  if (deg > 70)  deg = 70;
  float a = deg * 0.017453f;
  int hx = 14, hy = 58;                          /* hip */
  int sx = hx + (int)lroundf(24 * sinf(a));      /* shoulder */
  int sy = hy - (int)lroundf(24 * cosf(a));
  int nx = hx + (int)lroundf(29 * sinf(a));      /* head centre */
  int ny = hy - (int)lroundf(29 * cosf(a)) - 2;
  fb_line(2, 61, 30, 61);                        /* seat */
  fb_line(2, 36, 2, 61);                         /* chair back */
  fb_thick(hx, hy, sx, sy);                      /* back / spine */
  fb_circle(nx, ny, 5, 0);                       /* head */
  fb_thick(hx, hy - 1, 32, hy - 1);              /* thigh */
  fb_thick(34, hy, 34, 63);                      /* lower leg */
  int ex = sx + 9, ey = sy + 10;                 /* arm reaching to the desk */
  fb_line(sx, sy, ex, ey);
  fb_line(ex, ey, ex + 8, ey);
}


/* ===================== extra OLED pages (rotate while sitting well) ===================== */

/* rotation without the week log: main page, face page, head-down page (only with 2nd sensor) */
static uint8_t page_pick(uint32_t now)
{
  if (page_fixed >= 0) return (uint8_t)page_fixed;
  uint32_t extra = neck_ok ? 2 : 1;
  uint32_t c = now % (PAGE_MAIN_MS + extra * PAGE_OTHER_MS);
  if (c < PAGE_MAIN_MS) return 0;
  return (c - PAGE_MAIN_MS) / PAGE_OTHER_MS == 0 ? 4 : 5;
}

static void fb_g(int x, uint8_t row, uint8_t id)          /* one 16x16 Chinese character */
{
  for (uint8_t p = 0; p < 2; p++)
    for (uint8_t i = 0; i < 16; i++)
      if (x + i >= 0 && x + i < 128) oled_fb[row + p][x + i] = zh_glyph[id][p * 16 + i];
}

static int fb_gs(int x, uint8_t row, const uint8_t *ids, uint8_t n)   /* returns next x */
{
  for (uint8_t i = 0; i < n; i++, x += 16) fb_g(x, row, ids[i]);
  return x;
}

static int fb_big(int x, int y, const char *s, uint8_t sc)  /* 5x7 font scaled by sc, any pixel y */
{
  for (; *s; s++) {
    char c = *s;
    if (c < 0x20 || c > 0x5A) c = '?';
    const uint8_t *g = font5x7[c - 0x20];
    for (int col = 0; col < 5; col++)
      for (int b = 0; b < 7; b++)
        if (g[col] & (1 << b)) fb_rect(x + col * sc, y + b * sc, x + col * sc + sc - 1, y + b * sc + sc - 1, 1);
    x += 6 * sc;
  }
  return x;
}

static void fb_dots(uint8_t pg)                          /* page indicator, top right */
{
  uint8_t n = neck_ok ? 3 : 2, cur = pg == 0 ? 0 : (pg == 5 ? 2 : 1);   /* main, face, head-down */
  for (uint8_t i = 0; i < n; i++) {
    int x = 117 - (n - 1 - i) * 6;
    if (i == cur) fb_rect(x - 1, 2, x + 2, 5, 1);    /* current page: big dot */
    else         fb_rect(x, 3, x + 1, 4, 1);        /* other pages: small dot */
  }
}

static uint8_t wd_glyph(uint8_t wd) { return wd == 7 ? G_RI : (uint8_t)(G_W1 + wd - 1); }

static void page_clock(uint32_t now)
{
  char t[24];
  uint8_t sit_txt[2] = { G_YI, G_ZUO };
  if (clock_is_set()) {
    DateTime_t d; rtc_get(&d);
    sprintf(t, "%04u-%02u-%02u", d.y, d.mo, d.d);
    fb_text(0, 0, t, 1);
    sprintf(t, (now / 500) % 2 ? "%02u:%02u" : "%02u %02u", d.h, d.mi);   /* blinking colon */
  } else {
    fb_text(0, 0, "CLOCK NOT SET", 1);
    strcpy(t, "--:--");
  }
  fb_big(19, 17, t, 3);                                  /* 90 x 21 px */
  int x = fb_gs(0, 6, sit_txt, 2);
  sprintf(t, "%lu", sit_ms / 60000UL);
  x = fb_big(x + 4, 49, t, 2);
  fb_g(x + 2, 6, G_FEN);
}

static void page_today(void)
{
  char t[16];
  uint8_t title[4] = { G_JIN, G_RI, G_TONG, G_JI }, l1[2] = { G_SHI, G_YONG }, l2[2] = { G_TUO, G_BEI }, l3[2] = { G_TI, G_XING };
  DayLog_t *d = &days[0];
  fb_gs(0, 0, title, 4);
  int x;
  x = fb_gs(0, 2, l1, 2); sprintf(t, "%lu", d->use_s / 60);  x = fb_big(x + 8, 17, t, 2); fb_g(x + 2, 2, G_FEN);
  x = fb_gs(0, 4, l2, 2); sprintf(t, "%lu%%", d->use_s ? d->slouch_s * 100 / d->use_s : 0); fb_big(x + 8, 33, t, 2);
  x = fb_gs(0, 6, l3, 2); sprintf(t, "%u", d->alerts);       x = fb_big(x + 8, 49, t, 2); fb_g(x + 2, 6, G_CI);
}

static void page_week(void)
{
  uint8_t title[4] = { G_BEN, G_ZHOU, G_JI2, G_LU };
  fb_gs(0, 0, title, 4);
  fb_line(8, 47, 119, 47);                               /* base line */
  for (int k = 0; k < 7; k++) {
    DayLog_t *d = &days[6 - k];                          /* oldest on the left, today on the right */
    int x = 8 + k * 16;
    if (d->use_s >= 60) {
      uint32_t good = 100 - d->slouch_s * 100 / d->use_s;   /* % of time sitting well */
      int h = (int)(good * 28 / 100);
      if (k == 6) fb_rect(x + 3, 46 - h, x + 12, 46, 1);    /* today: solid */
      else { fb_rect(x + 3, 46 - h, x + 12, 46, 0); fb_rect(x + 5, 46 - h + 2, x + 10, 46, 1); }
    }
    if (d->y) fb_g(x, 6, wd_glyph(weekday(d->y, d->mo, d->d)));
  }
  fb_line(104, 63, 119, 63);                             /* underline today */
}

static void page_face(uint32_t now)
{
  char t[12];
  uint32_t sc = score();
  int cx = 30, cy = 36;
  fb_circle(cx, cy, 24, 0); fb_circle(cx, cy, 23, 0);
  if (sc >= 60 || (now / 300) % 8) {                     /* blink the eyes now and then */
    fb_circle(cx - 8, cy - 7, 3, 1); fb_circle(cx + 8, cy - 7, 3, 1);
  } else {
    fb_line(cx - 11, cy - 7, cx - 5, cy - 7); fb_line(cx + 5, cy - 7, cx + 11, cy - 7);
  }
  for (int x = -10; x <= 10; x++) {                      /* mouth: smile / flat / frown */
    float u = 1.0f - (x / 10.0f) * (x / 10.0f);
    int y = sc >= 85 ? cy + 6 + (int)(6 * u) : sc >= 60 ? cy + 9 : cy + 13 - (int)(5 * u);
    fb_px(cx + x, y, 1); fb_px(cx + x, y + 1, 1);
  }
  sprintf(t, "%lu", sc);
  fb_big(sc >= 100 ? 64 : 73, 14, t, 3);
  if (sc >= 85)      { uint8_t m[2] = { G_HEN, G_BANG }; fb_gs(80, 5, m, 2); }
  else if (sc >= 60) { uint8_t m[2] = { G_JIA, G_YOU };  fb_gs(80, 5, m, 2); }
  else               { uint8_t m[3] = { G_YAO, G_ZUO, G_ZHENG }; fb_gs(72, 5, m, 3); }
}

/* one 16x16 Chinese character drawn 2x bigger (32x32) at any pixel position */
static void fb_g2(int x, int y, uint8_t id)
{
  for (int c = 0; c < 16; c++)
    for (int r = 0; r < 16; r++)
      if (zh_glyph[id][(r / 8) * 16 + c] & (1 << (r % 8))) fb_rect(x + c * 2, y + r * 2, x + c * 2 + 1, y + r * 2 + 1, 1);
}

static void fb_invert(int x, uint8_t row, int w, uint8_t rows)
{
  for (uint8_t p = 0; p < rows; p++)
    for (int i = 0; i < w && x + i < 128; i++) oled_fb[row + p][x + i] ^= 0xFF;
}

/* page 5: head-down minutes today (needs the 2nd sensor) */
static void page_head(void)
{
  char t[16];
  uint8_t title[4] = { G_JIN, G_RI, G_DI, G_TOU };
  fb_gs(0, 0, title, 4);
  sprintf(t, "%lu", days[0].head_s / 60);
  int x = fb_big(8, 20, t, 3);
  fb_g(x + 4, 3, G_FEN);
  if (head_down) { uint8_t m[3] = { G_DI, G_TOU, G_ZHONG }; fb_gs(0, 6, m, 3); }   /* "head down now" */
  else { char a[12]; sprintf(t, "HEAD %s", f1(a, head_rel)); fb_text(0, 7, t, 1); }
}

/* shown for 2.5 s after the mode changes */
static void page_splash(void)
{
  char t[24];
  if (mode == MODE_CLASS) {
    fb_g2(0, 0, G_SHANG); fb_g2(32, 0, G_KE);
    fb_g2(64, 0, G_MO); fb_g2(96, 0, G_SHIK);
    uint8_t m[4] = { G_QING, G_SHENG, G_TI, G_XING };     /* soft reminder */
    fb_gs(0, 5, m, 4);
    fb_text(0, 7, "NO SIT TIMER", 1);
  } else {
    fb_g2(0, 0, G_ZAI); fb_g2(32, 0, G_HOME);
    fb_g2(64, 0, G_MO); fb_g2(96, 0, G_SHIK);
    uint8_t m[2] = { G_JIU, G_ZUO };                      /* sitting reminder: N min */
    int x = fb_gs(0, 5, m, 2);
    sprintf(t, "%lu", SIT_DEMO_S ? (uint32_t)SIT_DEMO_S : p_sit_min);
    x = fb_big(x + 4, 41, t, 2);
    if (SIT_DEMO_S) fb_big(x + 2, 41, "S", 2); else fb_g(x + 2, 5, G_FEN);
    sprintf(t, "%lu STEPS+%lu TWIST", p_walk, p_twist);
    fb_text(0, 7, t, 1);
  }
}

/* stand-up task: walk N steps + twist M times */
static void page_task(uint32_t now)
{
  char t[16];
  if ((now / 400) % 2) fb_zh(0, 0, ZH_STAND);
  sprintf(t, "%luM", sit_ms / 60000UL);
  fb_text(128 - 6 * strlen(t), 0, t, 1);
  fb_g(0, 2, G_ZOU);                                     /* walk  12/20 steps */
  sprintf(t, "%lu/%lu", task_steps > p_walk ? p_walk : task_steps, p_walk);
  int x = fb_big(22, 17, t, 2);
  fb_g(x + 2, 2, G_BU);
  if (p_twist) {                                         /* twist  1/3 times */
    fb_g(0, 4, G_ZHUAN); fb_g(16, 4, G_YAO2);
    sprintf(t, "%lu/%lu", task_twists > p_twist ? p_twist : task_twists, p_twist);
    x = fb_big(38, 33, t, 2);
    fb_g(x + 2, 4, G_CI);
  }
  /* progress bar for the whole task */
  uint32_t need = p_walk + p_twist * 5;                  /* one twist counts like 5 steps */
  uint32_t got  = (task_steps > p_walk ? p_walk : task_steps) +
                  (task_twists > p_twist ? p_twist : task_twists) * 5;
  fb_rect(0, 54, 127, 62, 0);
  if (got) fb_rect(0, 54, (int)(127 * got / need), 62, 1);
}

/* left the seat: everything paused */
static void page_away(uint32_t now)
{
  char t[16];
  uint8_t m[2] = { G_LI, G_ZUO2 };
  int x = fb_gs(0, 0, m, 2);
  fb_zh((uint8_t)x, 0, ZH_PAUSE);
  uint32_t s = (now - away_start) / 1000;
  sprintf(t, "%lu:%02lu", s / 60, s % 60);
  fb_big(10, 20, t, 3);
  sprintf(t, "STEPS %lu", steps_total);
  fb_text(0, 7, t, 1);
  if (s * 1000UL >= BREAK_MS) fb_text(80, 7, "BREAK OK", 1);
}

/* v8: nobody at the desk (shown 3 s, then the screen is switched off) */
static void page_desk(uint32_t now)
{
  char t[20];
  uint8_t m[4] = { G_MEI, G_REN, G_XING2, G_DIAN };      /* "nobody - power save" */
  fb_gs(0, 0, m, 2); fb_gs(64, 0, m + 2, 2);
  uint32_t s = (now - desk_start) / 1000 + pir_wait_min * 60UL;
  sprintf(t, "%lu:%02lu", s / 60, s % 60);
  fb_big(10, 22, t, 3);
  fb_text(0, 7, "MOVE = WAKE UP", 1);
}

/* v8: welcome back + hint to zero again */
static void page_welcome(void)
{
  uint8_t a[4] = { G_HUAN, G_YING, G_HUI, G_LAI };       /* welcome back */
  uint8_t b[1] = { G_AN };                               /* press */
  uint8_t c[2] = { G_GUI, G_LING };                      /* zero */
  fb_gs(32, 0, a, 4);
  int x = fb_gs(16, 4, b, 1);
  x = fb_big(x + 2, 36, "B1", 2);
  fb_gs(x + 2, 4, c, 2);
  fb_text(4, 7, "IF SENSOR WAS OFF", 1);
}

/* build the whole screen in RAM */
static void oled_render(void)
{
  char t[24], a[12];
  uint32_t now = HAL_GetTick();
  fb_clear();
  if (!sensor_ok) {
    fb_zh(0, 1, ZH_ERR);
    fb_text(0, 4, "MPU6050 NOT FOUND", 1);
    fb_text(0, 6, "CHECK PB8/PB9 WIRES", 1);
    return;
  }
  if (gcal_n < GYRO_CAL_N) {
    fb_zh(0, 1, ZH_CAL);
    fb_zh(0, 4, ZH_KEEP);
    return;
  }

  /* special screens first: new mode name, stand-up task, away from the seat */
  if ((int32_t)(splash_until - now) > 0) { page_splash(); return; }
  if (sit_alert && state != ST_ALERT && !learning) { page_task(now); return; }
  if (away && !learning) { page_away(now); return; }
  if (desk_empty) { page_desk(now); return; }
  if ((int32_t)(welcome_until - now) > 0 && state != ST_ALERT) { page_welcome(); return; }

  /* while you sit well, rotate through the extra pages; any warning jumps back to the main page */
  uint8_t pg = ((state == ST_NORMAL || state == ST_PAUSE) && !sit_alert && !learning) ? page_pick(now) : 0;
  if (pg == 5 && !neck_ok) pg = 0;
  if (pg) {
    if (pg == 1) page_clock(now);
    else if (pg == 2 && USE_WEEKLOG) page_today();
    else if (pg == 3 && USE_WEEKLOG) page_week();
    else if (pg == 2 || pg == 3) page_face(now);
    else if (pg == 4) page_face(now);
    else page_head();
    fb_dots(pg);
    return;
  }

  /* top: status in Chinese, blinking when an alert needs attention */
  uint8_t blink = (now / 400) % 2;
  if (learning)               fb_zh(0, 0, ZH_LEARN);
  else if (state == ST_ALERT) { if (!blink) fb_zh(0, 0, ZH_ALERT); }
  else if (sit_alert)         { if (!blink) fb_zh(0, 0, ZH_STAND); }
  else if (state == ST_TIMING) fb_zh(0, 0, ZH_WATCH);
  else if (state == ST_PAUSE)  fb_zh(0, 0, ZH_PAUSE);
  else if (head_down)        { uint8_t m[3] = { G_DI, G_TOU, G_ZHONG }; fb_gs(0, 0, m, 3); }
  else                         fb_zh(0, 0, ZH_GOOD);
  sprintf(t, "%lu", score());                           /* score, top right */
  fb_text(128 - 12 * strlen(t), 0, t, 2);

  /* left: person leaning like you */
  draw_person(g_dp);

  /* right: big pitch number */
  sprintf(t, "%s", f1(a, g_dp));
  fb_text(48, 2, t, 2);
  fb_circle(48 + 12 * strlen(t) + 3, 19, 2, 0);         /* degree sign */

  /* bar: 0 .. 2 x threshold, tick at the threshold */
  int x0 = 48, x1 = 126, ytop = 36, ybot = 42;
  float full = p_angle * 2.0f;
  float v = g_dp < 0 ? 0 : (g_dp > full ? full : g_dp);
  int fill = x0 + (int)((x1 - x0) * v / full);
  int tick = x0 + (x1 - x0) / 2;
  fb_rect(x0, ytop, x1, ybot, 0);
  if (fill > x0) fb_rect(x0, ytop, fill, ybot, 1);
  fb_line(tick, ytop - 3, tick, ybot + 1);              /* limit mark */

  /* bottom: sitting time and side lean */
  uint32_t m = sit_ms / 60000UL;
  if (learning) {
    uint32_t left = (LEARN_MS - (now - learn_start)) / 1000;
    sprintf(t, "LEARN %lu:%02lu", left / 60, left % 60);
  } else if (state == ST_TIMING) {
    uint32_t left = (p_time_s * 1000UL - (now - over_start) + 999) / 1000;
    sprintf(t, "ALERT %luS", left);
  } else {
    sprintf(t, "SIT %lu:%02lu", m / 60, m % 60);
  }
  fb_text(48, 6, t, 1);
  sprintf(t, "R%s N%lu", f1(a, g_dr), alert_count);
  fb_text(48, 7, t, 1);
  /* bottom right: mode mark (class / home), drawn inverted when quiet mode is on */
  fb_g(112, 6, mode == MODE_CLASS ? G_KE : G_HOME);
  if (quiet) fb_invert(112, 6, 16, 2);
}

/* call every 10 ms: sends ONE page per call so the 10 ms loop is never blocked long */
static void oled_task(uint32_t now)
{
  if (!oled_addr) return;
  uint8_t want_off = desk_empty && now - desk_start >= SCREEN_OFF_MS;   /* v8: power save */
  if (want_off != oled_off) {
    uint8_t c = want_off ? 0xAE : 0xAF;                 /* display off / on */
    oled_cmd(&c, 1);
    oled_off = want_off;
    oled_page = 8; oled_last = 0;                       /* redraw at once when it wakes */
  }
  if (oled_off) return;
  if (oled_page >= 8) {
    if (now - oled_last < 200) return;     /* refresh every 200 ms */
    oled_last = now;
    oled_render();
    oled_page = 0;
  }
  uint8_t pos[3] = { (uint8_t)(0xB0 + oled_page),
                     (uint8_t)(0x00 | (OLED_COL_OFFSET & 0x0F)),
                     (uint8_t)(0x10 | (OLED_COL_OFFSET >> 4)) };
  oled_cmd(pos, 3);
  if (HAL_I2C_Mem_Write(&hi2c1, oled_addr, 0x40, 1, oled_fb[oled_page], 128, 20) != HAL_OK)
    uart_puts("ERR OLED write\r\n");                    /* 0x40 = data */
  oled_page++;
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
  MX_LPUART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  __HAL_RCC_TIM3_CLK_ENABLE();   /* make sure TIM3 has its clock, then set it up again */
  MX_TIM3_Init();
  if (USE_BT) bt_init();         /* Bluetooth HC-05 on USART1 PA9/PA10 (off: pins used by LCD) */
  bar_init();                    /* 74HC595 LED bar: D11 data, D12 clock, D10 latch */
  bar_write(0);
  bar_test_until = HAL_GetTick() + 1700;   /* power-on: running light = wiring check */
  uart_puts("\r\n=== Posture reminder v8 (v7 + IR backrest + PIR desk-empty + DS1302 clock) ===\r\n");
  ir_init();                     /* IR backrest sensor: OUT -> A3 (PB0) */
  params_load();
  if (p_time_s == 10) p_time_s = 5;     /* old default 10 s saved in flash -> new default 5 s */
  print_params();
  rtc_init();
  ds_ok = ds_init();                     /* v8: DS1302 battery clock */
  {
    DateTime_t t;
    if (ds_get(&t)) { rtc_set(&t); uart_puts("clock loaded from DS1302 (battery)\r\n"); }
    else if (ds_ok) uart_puts("DS1302 found but time not set: dashboard or 'clock ...' command will set it\r\n");
    else uart_puts("no DS1302: time is lost when USB is unplugged\r\n");
  }
  pir_init();                            /* v8: HC-SR501 on D9 */
  lcd_init();                            /* v8: LCD2004 countdown on D8/D2 (own I2C) */
  print_clock();
  log_load();
  out_init();
  out_update(0, 0, 0);
  HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
  sensor_ok = mpu_init();
  neck_ok = neck_init();
  uart_puts(neck_ok ? "2nd sensor (head) found at 0x69: head-down time ON\r\n"
                    : "no 2nd sensor at 0x69: head-down time OFF\r\n");
  oled_init();
  uart_puts("type help for commands\r\n");
  HAL_TIM_Base_Start_IT(&htim6);          /* 10 ms tick */
  uint32_t retry_t = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uart_poll();
    if (!tick_flag) continue;
    tick_flag = 0;
    uint32_t now = HAL_GetTick();

    if (!sensor_ok) {
      /* self-test failed: red LED fast blink, retry every second */
      leds(0, 0, (now / 100) % 2);
      out_update(0, now, 0);
      bar_update(now);
      if (now - retry_t >= 1000) { retry_t = now; sensor_ok = mpu_init(); }
      lcd_task(now);                     /* LCD says NO MPU6050 instead of freezing */
      oled_task(now);
      continue;
    }

    if (!mpu_update()) {
      uart_puts("ERR I2C read\r\n");
      sensor_ok = 0;
      continue;
    }
    if (gcal_n < GYRO_CAL_N) {           /* first second: measuring gyro offset */
      leds(0, (now / 200) % 2, 0);
      lcd_task(now);
      oled_task(now);
      continue;
    }

    float rp = fus_p * PITCH_SIGN;
    float rr = fus_r * ROLL_SIGN;
    if (first_sample) {                  /* start output filter and zero at first reading */
      f_pitch = rp; f_roll = rr;
      zero_pitch = rp; zero_roll = rr;   /* power-on posture = zero */
      first_sample = 0;
    }
    f_pitch += p_alpha * (rp - f_pitch);    /* 1st-order low-pass */
    f_roll  += p_alpha * (rr - f_roll);

    float dp = f_pitch - zero_pitch;
    float dr = f_roll  - zero_roll;
    g_dp = dp; g_dr = dr;
    g_dacc = acc_p * PITCH_SIGN - zero_pitch;   /* accel-only pitch, to compare */

    neck_update();
    button_poll(now);
    step_detect(now);
    away_step(now);
    pir_step(now);
    ir_step(now);
    twist_detect();
    if (!learning && !params_from_flash && learn_start == 0) learn_begin(now); /* first use */
    if (learning)   learn_step(dp, dr, now);
    else if (sit_alert) {                /* stand-up task: bending and twisting is expected, no posture alert */
      if (state == ST_TIMING || state == ST_ALERT) set_state(ST_NORMAL, now);
    }
    else if (!away && !desk_empty) fsm_step(dp, dr, now);   /* walking around / desk empty: no posture alert */
    head_step(dp, now);
    sit_step(now);
    task_check(now);
    log_step(now, !learning && !away && !desk_empty && state != ST_PAUSE,
             state == ST_TIMING || state == ST_ALERT, head_down && state != ST_PAUSE);

    /* outputs: posture alert wins over sitting alert; pause and walking keep it silent */
    uint8_t blink = (now / 300) % 2;
    if (desk_empty) leds((now % 3000) < 60, 0, 0);     /* v8: desk empty = short green blink every 3 s */
    else
    leds(state == ST_NORMAL && !away ? 1 : (away && blink),
         state == ST_TIMING || (sit_alert && blink),
         state == ST_ALERT);
    uint8_t om = 0;
    if ((int32_t)(ok_beep_until - now) > 0)  om = 6;                    /* task done: happy chirp */
    else if (state == ST_ALERT)               om = (mode == MODE_CLASS) ? 5 : alert_level(now);
    else if (sit_alert && !away && !desk_empty && state != ST_PAUSE && (still_ms >= SIT_BEEP_STILL_MS || now - sit_alert_t < 3000)) om = 4;  /* moving = silent */
    out_update(quiet ? 0 : om, now, dp);
    bar_update(now);
    lcd_task(now);
    oled_task(now);

    if (stream) {
      char msg[140], a[12], b[12], c[12];
      char d2[12], e2[12];
      sprintf(msg, "t=%lu pitch=%s roll=%s acc=%s state=%s |a|x100=%s yaw=%s steps=%lu\r\n",
              now, f1(a, dp), f1(b, dr), f1(c, g_dacc), st_name[state],
              f1(d2, am_f * 100.0f), f1(e2, yaw), steps_total);
      uart_puts(msg);
    }
    if (dash && ++dash_div >= 10) {      /* 10 Hz line for the PC dashboard */
      char msg[256];
      dash_div = 0;
      /* D,t,pitch*10,roll*10,accpitch*10,state,score,sit_s,alerts,sit_alert,angle*10,roll*10,time,sit_min,learn_left_s,level,quiet,
       *   v6: mode(1 class 2 home),away,task_steps,walk,task_twists,twist,head_down,head_rel*10,neck_ok,head_today_s,steps_total */
      uint32_t ll = learning ? (LEARN_MS - (now - learn_start)) / 1000 : 0;
      int n = sprintf(msg, "D,%lu,%ld,%ld,%ld,%d,%lu,%lu,%lu,%d,%ld,%ld,%lu,%lu,%lu,%d,%d",
              now, lroundf(dp * 10), lroundf(dr * 10), lroundf(g_dacc * 10),
              (int)state, score(), sit_ms / 1000, alert_count, sit_alert,
              lroundf(p_angle * 10), lroundf(p_roll * 10), p_time_s, p_sit_min,
              ll, state == ST_ALERT ? alert_level(now) : 0, quiet);
      n += sprintf(msg + n, ",%d,%d,%lu,%lu,%lu,%lu,%d,%ld,%d,%lu,%lu",
              mode, away, task_steps, p_walk, task_twists, p_twist, head_down,
              lroundf(head_rel * 10), neck_ok, days[0].head_s, steps_total);
      /* v8: pir_now, desk_empty, pir_alive, desk_empty_today_s, ds_ok */
      sprintf(msg + n, ",%d,%d,%d,%lu,%d,%d\r\n", pir_now, desk_empty, pir_alive, days[0].desk_s, ds_ok, back_on);   /* + back_on */
      usb_puts(msg);                     /* USB: every line (10 Hz) */
      if (++bt_dash_div >= 3) { bt_dash_div = 0; bt_puts(msg); }  /* BT 9600: about 3 Hz */
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration: HSI 16 MHz -> PLL -> 170 MHz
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
  * @brief I2C1 Initialization Function: 400 kHz fast mode, PB8 SCL / PB9 SDA
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10802D9B;            /* 400 kHz Fast Mode @ 170 MHz PCLK1 */
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function: 115200 8N1 (ST-LINK virtual COM)
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{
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
}

/**
  * @brief TIM3 Initialization Function: PWM CH1 on PB4, 1 MHz count, 1 kHz period
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;                /* 170 MHz / 170 = 1 MHz */
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;                   /* 1 MHz / 1000 = 1 kHz  */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief TIM6 Initialization Function: 170 MHz / 17000 / 100 = 100 Hz (10 ms)
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 16999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED_G_Pin|LED_Y_Pin|LED_R_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 (B1, both edges) */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_G_Pin LED_Y_Pin LED_R_Pin */
  GPIO_InitStruct.Pin = LED_G_Pin|LED_Y_Pin|LED_R_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file; (void)line;
}
#endif /* USE_FULL_ASSERT */
