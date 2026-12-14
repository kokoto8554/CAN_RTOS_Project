/**
  ******************************************************************************
  * @file    input_controller.c
  * @brief   FreeRTOS Input_Controller Coordinator & Task Implementations
  *
  *  [FreeRTOS Tasks]
  *   1. SafetyInputTask (Prio 3, 10ms) : Buttons, E-Stop NC/NO, LEDs, CAN 0x050,
  *                                       closed-loop speed mode grant (standstill only)
  *   2. CanTxTask       (Prio 3, event): Pumps queued CAN frames to bxCAN mailboxes
  *   3. SerialBridgeTask(Prio 2, event): Parses split USB 'W'/'A'/'B'/'S' frames;
  *                                       All CAN comms require ignition ON (ECU != OFF),
  *                                       Wheel (0x102) active when ignition ON,
  *                                       Accel/Brake (0x103/0x101) gated by RUN
  *   4. TelemetryTask   (Prio 1, 50ms) : Binary 'T' telemetry frames (20 Hz) on UART2,
  *                                       plus a text status line every 400ms
  ******************************************************************************
  */
#include "input_controller.h"
#include "can_bus.h"
#include "safety_io.h"
#include "uart_log.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <string.h>

extern UART_HandleTypeDef huart2;

#define UART_RX_QUEUE_LEN           128U
#define SAFETY_POLL_PERIOD_MS       10U
#define CAN_TX_IDLE_WAIT_MS         100U

/* ---------- Shared ECU Runtime State ---------- */
static volatile bool       s_powered        = false;
static volatile bool       s_latched        = false;
static volatile EcuState_t s_state          = ECU_OFF;
static volatile uint8_t    s_pending_scmd   = 0U;
static volatile bool       s_speed_mode     = false;  /* Closed-loop speed mode granted */

static volatile int16_t    s_wheel_permille = 0;
static volatile uint16_t   s_accel_permille = 0U;
static volatile uint16_t   s_brake_permille = 0U;
static volatile uint8_t    s_jetson_flags   = 0U;
static volatile TickType_t s_last_usb_tick  = 0;
static volatile bool       s_usb_ever_rx    = false;

static QueueHandle_t s_uartRxQueue = NULL;

/* ========================================================================== */
/* ECU State Helpers                                                          */
/* ========================================================================== */

static bool is_jetson_link_alive(TickType_t now_tick)
{
  if (!s_usb_ever_rx) return false;
  return (now_tick - s_last_usb_tick) <= pdMS_TO_TICKS(JETSON_LINK_TIMEOUT_MS);
}

static EcuState_t decide_state(void)
{
  if (!s_powered)                  return ECU_OFF;
  if (SafetyIO_IsSwitchFault())    return ECU_FAULT;
  if (SafetyIO_IsEstopActive())    return ECU_ESTOP;
  if (s_latched)                   return ECU_WAIT_RESTART;
  return ECU_RUN;
}

static uint8_t build_ecu_flags(TickType_t now_tick)
{
  uint8_t flags = 0U;
  if (is_jetson_link_alive(now_tick) && ((s_jetson_flags & SERIAL_SYS_WHEEL_CONNECTED) != 0U))
  {
    flags |= ECU_FLAG_JETSON_LINK_OK;
  }
  if (SafetyIO_IsEstopActive())
  {
    flags |= ECU_FLAG_HW_ESTOP_ACTIVE;
  }
  if ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) != 0U)
  {
    flags |= ECU_FLAG_JETSON_ESTOP;
  }
  if (s_speed_mode)
  {
    flags |= ECU_FLAG_SPEED_MODE;
  }
  return flags;
}

EcuState_t InputController_GetState(void)
{
  return s_state;
}

bool InputController_SteeringEnable(void)
{
  return s_state != ECU_OFF;
}

bool InputController_MotorEnable(void)
{
  return (s_state == ECU_RUN) && ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) == 0U);
}

/* Grants / revokes closed-loop speed mode. Any non-drivable state falls back to open
 * loop at once; a change of mode is only accepted while the car is verifiably stopped
 * (fresh 0x200 feedback with zero PWM and ~zero RPM, accel released).
 * Returns true if the granted mode changed. */
static bool update_speed_mode(TickType_t now_tick, bool motor_enable)
{
  bool prev = s_speed_mode;

  if (!motor_enable || !is_jetson_link_alive(now_tick))
  {
    s_speed_mode = false;
  }
  else
  {
    bool req = ((s_jetson_flags & SERIAL_SYS_SPEED_MODE_REQ) != 0U);
    if (req != s_speed_mode)
    {
      CanMotorFeedbackPayload_t fb;
      CanBus_GetMotorFeedback(&fb);
      bool standstill = CanBus_IsMotorFeedbackFresh(now_tick) &&
                        (fb.pwm_pct == 0) &&
                        (fb.rpm_x10 < 50) && (fb.rpm_x10 > -50) &&
                        (s_accel_permille == 0U);
      if (standstill)
      {
        s_speed_mode = req;
      }
    }
  }
  return s_speed_mode != prev;
}

/* ========================================================================== */
/* Serial Frame Dispatch Helpers                                              */
/* ========================================================================== */

static inline bool is_valid_channel_byte(uint8_t ch)
{
  return (ch == SERIAL_CH_WHEEL) ||
         (ch == SERIAL_CH_ACCEL) ||
         (ch == SERIAL_CH_BRAKE) ||
         (ch == SERIAL_CH_SYSTEM);
}

static void handle_serial_frame(uint8_t ch, int16_t val, uint8_t seq)
{
  s_last_usb_tick = xTaskGetTickCount();
  s_usb_ever_rx   = true;

  switch (ch)
  {
    case SERIAL_CH_WHEEL:
    {
      if (val < -1000) val = -1000;
      if (val >  1000) val =  1000;
      if (InputController_SteeringEnable())
      {
        s_wheel_permille = val;
        CanBus_SendWheel(val, InputController_MotorEnable(), seq);
      }
      else
      {
        s_wheel_permille = 0;
      }
      break;
    }

    case SERIAL_CH_ACCEL:
    {
      uint16_t a = (val < 0) ? 0U : (val > 1000 ? 1000U : (uint16_t)val);
      if (InputController_MotorEnable())
      {
        s_accel_permille = a;
        CanBus_SendAccel(a, true, seq, false);
      }
      else
      {
        s_accel_permille = 0U;
      }
      break;
    }

    case SERIAL_CH_BRAKE:
    {
      uint16_t b = (val < 0) ? 0U : (val > 1000 ? 1000U : (uint16_t)val);
      if (InputController_MotorEnable())
      {
        s_brake_permille = b;
        CanBus_SendBrake(b, seq, false);
      }
      else
      {
        /* Mirror what is on the bus: with ignition ON but drive cut (ESTOP, Jetson
         * E-Stop, ...) the last CAN brake command is the 1000 safety brake, not 0.
         * Writing 0 here made telemetry brake flicker 0<->1000 against the 'S'
         * handler below during a Jetson E-Stop. */
        s_brake_permille = InputController_SteeringEnable() ? 1000U : 0U;
      }
      break;
    }

    case SERIAL_CH_SYSTEM:
    {
      uint8_t sys = (uint8_t)((uint16_t)val & 0xFFU);
      uint8_t cmd_bits = sys & SERIAL_SYS_CMD_MASK;
      if (cmd_bits != 0U)
      {
        s_pending_scmd |= cmd_bits;
      }
      s_jetson_flags = sys & (SERIAL_SYS_WHEEL_CONNECTED | SERIAL_SYS_JETSON_ESTOP |
                              SERIAL_SYS_SPEED_MODE_REQ);
      if (InputController_SteeringEnable() &&
          (((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) != 0U) ||
           ((s_jetson_flags & SERIAL_SYS_WHEEL_CONNECTED) == 0U)))
      {
        s_accel_permille = 0U;
        s_brake_permille = 1000U;
        CanBus_SendAccel(0U, false, seq, true);
        CanBus_SendBrake(1000U, seq, true);
      }
      break;
    }

    default:
      break;
  }
}

/* ========================================================================== */
/* FreeRTOS Tasks                                                             */
/* ========================================================================== */

static void apply_remote_system_cmd(void)
{
  uint8_t scmd = s_pending_scmd;
  if (scmd == 0U) return;
  s_pending_scmd = 0U;

  if ((scmd & SERIAL_SYS_CMD_PWR_OFF) != 0U)
  {
    s_powered = false;
  }
  else if ((scmd & SERIAL_SYS_CMD_PWR_ON) != 0U)
  {
    s_powered = true;
  }

  if (((scmd & SERIAL_SYS_CMD_RESTART) != 0U) && s_powered && s_latched)
  {
    if (!SafetyIO_IsEstopActive() && SafetyIO_IsEstopRawNormal())
    {
      s_latched = false;
    }
  }
}

static void SafetyInputTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t   last_hb_ms = HAL_GetTick();
  uint8_t    alive_cnt = 0U;
  bool       prev_enable = false;
  bool       usb_timeout_latched = false;

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAFETY_POLL_PERIOD_MS));
    uint32_t   now_ms   = HAL_GetTick();
    TickType_t now_tick = xTaskGetTickCount();

    SafetyIoEvents_t ev = {0};
    SafetyIO_Poll(now_ms, &ev);

    if (ev.btn0_pressed)
    {
      s_powered = !s_powered;
      UartLog_Printf("[INPUT_ECU] BTN0 -> power %s\r\n", s_powered ? "ON" : "OFF");
    }

    apply_remote_system_cmd();

    if (s_powered && SafetyIO_IsEstopActive())
    {
      s_latched = true;
    }

    if (ev.btn1_pressed && s_powered && s_latched)
    {
      if (SafetyIO_IsEstopActive() || !SafetyIO_IsEstopRawNormal())
      {
        UartLog_Printf("[INPUT_ECU] BTN1 -> release hardware E-Stop first!\r\n");
      }
      else
      {
        s_latched = false;
        UartLog_Printf("[INPUT_ECU] BTN1 -> restart OK\r\n");
      }
    }

    if (ev.btn2_pressed)
    {
      UartLog_Printf("[INPUT_ECU] BTN2 pressed\r\n");
    }

    EcuState_t next_state = decide_state();
    bool state_changed = (next_state != s_state);
    s_state = next_state;

    bool cur_enable = InputController_MotorEnable();
    SafetyIO_UpdateLeds(now_ms, s_powered, s_state, cur_enable);
    bool mode_changed = update_speed_mode(now_tick, cur_enable);

    /* Immediate CAN safety broadcast on any state, enable or drive-mode change */
    if (state_changed || (cur_enable != prev_enable) || mode_changed)
    {
      uint8_t flags = build_ecu_flags(now_tick);
      if (s_state == ECU_OFF)
      {
        /* Entering OFF: clear cached state & flush queued frames before shutdown notice */
        s_wheel_permille = 0;
        s_accel_permille = 0U;
        s_brake_permille = 0U;
        CanBus_ResetMotorFeedback();
        CanBus_FlushTxQueue();
        CanBus_SendAccel(0U, false, alive_cnt, false);
        CanBus_SendBrake(1000U, alive_cnt, true);
        CanBus_SendEcuStatus(ECU_OFF, false, flags, alive_cnt++, false);
      }
      else
      {
        CanBus_SendEcuStatus(s_state, cur_enable, flags, alive_cnt++, true);
        if (!cur_enable)
        {
          CanBus_SendAccel(0U, false, alive_cnt, true);
          CanBus_SendBrake(1000U, alive_cnt, true);
        }
      }
      UartLog_Printf("[INPUT_ECU] STATE=%s motor=%s mode=%s\r\n",
                     can_proto_ecu_state_name((uint8_t)s_state),
                     cur_enable ? "ENABLE" : "CUT",
                     s_speed_mode ? "PI" : "OPEN");
      last_hb_ms = now_ms;
    }
    prev_enable = cur_enable;

    /* Check Jetson USB serial timeout during ECU_RUN */
    if (cur_enable && !is_jetson_link_alive(now_tick))
    {
      if (!usb_timeout_latched)
      {
        usb_timeout_latched = true;
        s_accel_permille = 0U;
        s_brake_permille = 1000U;
        CanBus_SendAccel(0U, false, alive_cnt, true);
        CanBus_SendBrake(1000U, alive_cnt, true);
      }
    }
    else
    {
      usb_timeout_latched = false;
    }

    /* Periodic 20 Hz CAN 0x050 heartbeat ONLY when ignition is ON */
    if ((s_state != ECU_OFF) && ((now_ms - last_hb_ms) >= ECU_STATUS_PERIOD_MS))
    {
      last_hb_ms = now_ms;
      CanBus_SendEcuStatus(s_state, cur_enable, build_ecu_flags(now_tick), alive_cnt++, false);
    }
  }
}

static void CanTxTask(void *argument)
{
  (void)argument;
  (void)CanBus_TryStart();

  for (;;)
  {
    CanBus_ProcessNextTx(pdMS_TO_TICKS(CAN_TX_IDLE_WAIT_MS), s_state == ECU_OFF);
  }
}

static void SerialBridgeTask(void *argument)
{
  (void)argument;
  uint8_t win[SERIAL_PACKET_SIZE];
  uint8_t win_len = 0U;
  uint8_t rx_byte = 0U;

  for (;;)
  {
    if (xQueueReceive(s_uartRxQueue, &rx_byte, portMAX_DELAY) != pdTRUE)
    {
      continue;
    }

    if (win_len == 0U && rx_byte != SERIAL_SOF_BYTE)
    {
      /* Single-key debug fallback when testing via raw serial terminal */
      if (rx_byte == 'p' || rx_byte == 'P')
      {
        s_pending_scmd |= (s_powered ? SERIAL_SYS_CMD_PWR_OFF : SERIAL_SYS_CMD_PWR_ON);
      }
      else if (rx_byte == 'r' || rx_byte == 'R')
      {
        s_pending_scmd |= SERIAL_SYS_CMD_RESTART;
      }
      continue;
    }

    win[win_len++] = rx_byte;
    if (win_len < SERIAL_PACKET_SIZE)
    {
      continue;
    }

    if (win[0] == SERIAL_SOF_BYTE &&
        is_valid_channel_byte(win[1]) &&
        win[5] == can_proto_serial_checksum(win))
    {
      int16_t val = (int16_t)((uint16_t)win[2] | ((uint16_t)win[3] << 8));
      handle_serial_frame(win[1], val, win[4]);
      win_len = 0U;
    }
    else
    {
      /* Shift window to next SOF candidate for clean resynchronization */
      memmove(&win[0], &win[1], SERIAL_PACKET_SIZE - 1U);
      win_len = SERIAL_PACKET_SIZE - 1U;
      while (win_len > 0U && win[0] != SERIAL_SOF_BYTE)
      {
        memmove(&win[0], &win[1], win_len - 1U);
        win_len--;
      }
    }
  }
}

static void put_telemetry_frame(uint8_t *dst, uint8_t field_id, int16_t value)
{
  uint16_t raw = (uint16_t)value;
  dst[0] = SERIAL_SOF_BYTE;
  dst[1] = SERIAL_CH_TELEMETRY;
  dst[2] = (uint8_t)(raw & 0xFFU);
  dst[3] = (uint8_t)(raw >> 8);
  dst[4] = field_id;
  dst[5] = can_proto_serial_checksum(dst);
}

/* Builds one full 'T' telemetry cycle (TLM_FIELD_COUNT frames, ECU field last). */
static void build_telemetry_frames(uint8_t out[TLM_FIELD_COUNT * SERIAL_PACKET_SIZE],
                                   const CanMotorFeedbackPayload_t *fb,
                                   bool fb_fresh)
{
  uint8_t flags = 0U;
  if (InputController_MotorEnable())                         flags |= TLM_FLAG_MOTOR_ENABLE;
  if (fb_fresh)                                              flags |= TLM_FLAG_MOTOR_FB_FRESH;
  if (SafetyIO_IsEstopActive())                              flags |= TLM_FLAG_HW_ESTOP;
  if ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) != 0U)      flags |= TLM_FLAG_JETSON_ESTOP;
  /* Report the mode the Motor ECU actually runs, not just what was granted here */
  if (fb_fresh && (fb->flags & MOTOR_FB_FLAG_SPEED_MODE) != 0U)  flags |= TLM_FLAG_SPEED_MODE;
  if (fb_fresh && (fb->flags & MOTOR_FB_FLAG_STALL_FAULT) != 0U) flags |= TLM_FLAG_STALL_FAULT;

  /* Never report a stale speed: zero motor values when 0x200 has gone quiet */
  int16_t rpm_x10 = fb_fresh ? fb->rpm_x10 : 0;
  int16_t pwm_pct = fb_fresh ? (int16_t)fb->pwm_pct : 0;
  int16_t tgt_x10 = fb_fresh ? (int16_t)((int16_t)fb->target_rpm_div2 * 20) : 0;
  int16_t ecu_val = (int16_t)(uint16_t)((uint16_t)(uint8_t)s_state | ((uint16_t)flags << 8));

  put_telemetry_frame(&out[TLM_FIELD_RPM_X10 * SERIAL_PACKET_SIZE], TLM_FIELD_RPM_X10, rpm_x10);
  put_telemetry_frame(&out[TLM_FIELD_PWM_PCT * SERIAL_PACKET_SIZE], TLM_FIELD_PWM_PCT, pwm_pct);
  put_telemetry_frame(&out[TLM_FIELD_STEER   * SERIAL_PACKET_SIZE], TLM_FIELD_STEER,   s_wheel_permille);
  put_telemetry_frame(&out[TLM_FIELD_ACCEL   * SERIAL_PACKET_SIZE], TLM_FIELD_ACCEL,   (int16_t)s_accel_permille);
  put_telemetry_frame(&out[TLM_FIELD_BRAKE   * SERIAL_PACKET_SIZE], TLM_FIELD_BRAKE,   (int16_t)s_brake_permille);
  put_telemetry_frame(&out[TLM_FIELD_TARGET_RPM_X10 * SERIAL_PACKET_SIZE], TLM_FIELD_TARGET_RPM_X10, tgt_x10);
  put_telemetry_frame(&out[TLM_FIELD_ECU     * SERIAL_PACKET_SIZE], TLM_FIELD_ECU,     ecu_val);
}

static void TelemetryTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint8_t    text_div  = 0U;
  uint8_t    frames[TLM_FIELD_COUNT * SERIAL_PACKET_SIZE];

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_BIN_PERIOD_MS));

    CanMotorFeedbackPayload_t fb;
    CanBus_GetMotorFeedback(&fb);
    bool fb_fresh = CanBus_IsMotorFeedbackFresh(xTaskGetTickCount());

    /* 20 Hz binary telemetry, written atomically under the UART log mutex */
    build_telemetry_frames(frames, &fb, fb_fresh);
    UartLog_WriteBytes(frames, sizeof(frames));

    if (++text_div < (TELEMETRY_PRINT_PERIOD_MS / TELEMETRY_BIN_PERIOD_MS))
    {
      continue;
    }
    text_div = 0U;

    uint32_t ack_cnt = 0U;
    uint32_t err_cnt = 0U;
    CanBus_GetStats(&ack_cnt, &err_cnt);

    int rpm_x10 = fb_fresh ? (int)fb.rpm_x10 : 0;
    int rpm_abs = (rpm_x10 < 0) ? -rpm_x10 : rpm_x10;

    UartLog_Printf(
        "[INPUT_ECU] st=%s en=%u mode=%s | W=%+d A=%u B=%u | CAN ack=%lu err=%lu m_rpm=%c%d.%d m_pwm=%d%%%s\r\n",
        can_proto_ecu_state_name((uint8_t)s_state),
        InputController_MotorEnable() ? 1U : 0U,
        s_speed_mode ? "PI" : "OPEN",
        (int)s_wheel_permille,
        (unsigned)s_accel_permille,
        (unsigned)s_brake_permille,
        (unsigned long)ack_cnt,
        (unsigned long)err_cnt,
        (rpm_x10 < 0) ? '-' : '+',
        rpm_abs / 10,
        rpm_abs % 10,
        fb_fresh ? (int)fb.pwm_pct : 0,
        fb_fresh ? "" : " (no 0x200)");
  }
}

/* ========================================================================== */
/* ISR Bridge, RTOS Hooks & Startup                                           */
/* ========================================================================== */

void InputController_UartRxByteFromISR(uint8_t byte)
{
  if (s_uartRxQueue == NULL) return;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  (void)xQueueSendFromISR(s_uartRxQueue, &byte, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  HAL_GPIO_WritePin(GPIOB, LED_GREEN_Pin | LED_RED_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
  for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;) {}
}

void InputController_RTOS_InitAndStart(void)
{
  HAL_Delay(50);
  uint32_t now_ms = HAL_GetTick();

  SafetyIO_Init(now_ms);
  s_powered = false;
  s_latched = false;
  s_state   = ECU_OFF;
  SafetyIO_UpdateLeds(now_ms, false, ECU_OFF, false);

  s_uartRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, sizeof(uint8_t));
  UartLog_Init();
  CanBus_Init();

  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

  UartLog_Printf("\r\n=== FreeRTOS Input Control ECU (CAN PA11/PA12 @ 500kbps) ===\r\n");
  UartLog_Printf("BTN0(red)=ignition  BTN1(green)=restart  USB=3-ch split(W/A/B)\r\n");
  if (SafetyIO_IsEstopActive())
  {
    UartLog_Printf("[WARN] E-Stop is currently pressed or NC wiring is open!\r\n");
  }

  (void)xTaskCreate(SafetyInputTask,  "SafetyIn",  256U, NULL, 3U, NULL);
  (void)xTaskCreate(CanTxTask,        "CanTx",     256U, NULL, 3U, NULL);
  (void)xTaskCreate(SerialBridgeTask, "UsbSplit",  256U, NULL, 2U, NULL);
  (void)xTaskCreate(TelemetryTask,    "Telemetry", 256U, NULL, 1U, NULL);

  vTaskStartScheduler();
}
