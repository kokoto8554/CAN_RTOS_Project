# Motor_Controller

> **`NUCLEO-F103RB` + FreeRTOS 기반 구동·조향 액추에이터 제어 ECU 펌웨어**  
> CAN 2.0A 버스(`PA11/PA12`, 500 kbps)로 `Input_Controller`의 시동·조향·페달 지령을 수신하여 **앞바퀴 조향 서보(`TIM3`, `MG996R`)**와 **뒷바퀴 L298N 엔코더 DC 모터(`TIM4`/`TIM2`)**를 실시간 제어(개루프 / 폐루프 PI)하고, RPM·PWM·모드·고장 상태를 `0x200`(DLC 8)으로 역전송합니다.

<p align="center">
  <img src="images/motor_ecu_hardware.jpg" alt="Motor_Controller 하드웨어 테스트벤치 구성 예시" width="90%" />
</p>

---

## 1. 핵심 역할 및 설계 특징

- **ECU 상태 연동 (`LOCKED` / `RUN` / `CUT`) & 300 ms CAN 워치독**: `ECU_OFF` 수신 또는 CAN 명령 프레임(`0x050`, `0x101`~`0x103`)이 **300 ms** 이상 끊기면 `LOCKED`로 전환하여 구동 모터를 즉시 정지하고, 앞바퀴 조향 서보를 현재 위치에 고정하며, `0x200` 피드백 송신을 중단합니다.
- **실차형 종방향 주행 동역학 (`50 Hz`)**: 단순 PWM 직결 대신 가상 속도(`s_speed_x10: 0..10000`) 모델로 부드러운 가속(풀악셀 약 3.0 s), 악셀 해제 시 엔진 브레이크 자연 감속(약 5.0 s), 비례 제동 및 85% 이상 급제동 2배 감속(약 0.4 s)을 구현합니다.
- **개루프 / 폐루프(PI + 피드포워드 + 출발 kick) 주행 모드**: 기본은 개루프(듀티 `40~80%` 매핑)이며, 운전자가 요청하면(핸들 `MODE` 버튼 / `m` 키) **정지 상태에서만** 폐루프 PI 속도 제어로 전환합니다. 두 모드는 같은 페달에서 동일한 목표 속도를 기준으로 공정하게 비교할 수 있습니다(3-1절).
- **쿼드러처 엔코더 피드백 (`50 Hz` 샘플, `10 Hz` 보고)**: `TIM2` 4체배 엔코더 카운터(`11 PPR × 4 × 감속비 9.6 = 422.4 counts/rev`)를 20 ms마다 읽어 최근 100 ms(5샘플) 슬라이딩 윈도우로 RPM을 계산합니다(분해능 약 1.4 RPM).
- **걸림 / 엔코더 고장 보호 & 하드웨어 페일세이프**: 듀티 ≥ `60%`에서 2.0초 동안 회전이 없으면 모터를 차단·래치하며, 로컬 Nucleo `B1` 버튼(`PC13`) E-Stop과 `HardFault`/`BusFault`/`MemManage`/FreeRTOS 훅 발생 시 즉시 `MOTOR1_IN1/IN2 = LOW`, `TIM4->CCR1 = 0`으로 하드웨어 차단을 수행합니다.

---

## 2. 하드웨어 배선도 및 핀맵

<p align="center">
  <img src="Motor_Controller_배선도.png" alt="Motor_Controller 배선도" width="95%" />
</p>

| 부품 / 단자 | Nucleo 핀 | STM32 핀 | 주변장치 / 규격 | 비고 |
|---|---|---|---|---|
| **CAN1 트랜시버 RX / TX** | — | `PA11` / `PA12` | `CAN1` (500 kbps, 81.25% SP) | `PA11` 내부 Pull-up, 120 Ω 종단 |
| **조향 서보 신호 (`MG996R`)** | `D12` | `PA6` | `TIM3_CH1` (50 Hz, 1 μs) | `PSC=63`, `ARR=19999` |
| **조향 서보 V+ / GND** | — | — | `LM2596` OUT+ (5.0 V) / OUT- | **Nucleo 5V 핀 연결 금지** |
| **L298N ENA (속도 PWM)** | `D10` | `PB6` | `TIM4_CH1` (2 kHz PWM) | `PSC=31`, `ARR=999` (`ENA` 점퍼 제거) |
| **L298N IN1 / IN2 (방향)** | `A5` / `A4` | `PC0` / `PC1` | GPIO Output PP | 정지/폴트 시 둘 다 LOW |
| **L298N +5V / +12V** | `5V` / 파워 8~9 V | — | 로직 5 V / 모터 8.0~9.0 V | `5V-EN` 점퍼 제거 시 로직 5 V 공급 |
| **엔코더 A상 / B상** | `A0` / `A1` | `PA0` / `PA1` | `TIM2` Encoder (`TI12`, Filter 5) | `VCC → 3V3`, `GND → 공통 GND` |
| **로컬 E-Stop / 상태 LED** | `B1` / `LD2` | `PC13` / `PA5` | 내장 버튼 / LED | 구동 중 100 ms, 정지 500 ms 점멸 |
| **디버그 UART2** | ST-LINK VCP | `PA2` / `PA3` | `USART2` (`115200 8N1`) | 텔레메트리 출력 및 서보 트림 키 |

> **전원 배선 주의사항**: 파워서플라이(-), L298N GND, LM2596 IN-/OUT-, 서보 GND, Nucleo GND는 반드시 **공통 GND**로 묶어야 합니다. 서보 전원은 전류 스파이크로 인한 MCU 리셋을 막기 위해 반드시 `LM2596` 5.0 V 출력을 사용하며, `LM2596 OUT+`는 Nucleo `5V`에 연결하지 않습니다.

---

## 3. 실차형 종방향 주행 동역학 & 개루프 PWM 램프

`DriveControlTask`(20 ms / 50 Hz)가 `MotorActuators_StepDrive()`를 호출해 가상 속도(`s_speed_x10: 0..10000`)를 계산한 뒤, 개루프 모드에서는 마찰 극복 최소 듀티(`40%`)~최대 안전 듀티(`80%`) 구간으로 선형 매핑하고 `±2% / 20 ms` 램프로 출력합니다.

<p align="center">
  <img src="images/longitudinal_dynamics_curve.png" alt="Motor_Controller 실차 종방향 동역학 및 L298N PWM 램프 시뮬레이션" width="95%" />
</p>

| 제어 파라미터 (`motor_actuators.h`) | 설정값 | 물리적 의미 |
|---|---:|---|
| `MOTOR_PWM_MIN_PERCENT` / `MAX_PERCENT` | `40%` / `80%` | 마찰 극복 기동 듀티 ~ 안전 상한 (`speed < 15‰` 시 0%) |
| `MOTOR_RAMP_STEP_PCT` | `2% / 20 ms` | 급가감속 시 전류 피크 억제용 PWM 슬루율 (`100%/s`) |
| `ACCEL_BASE_X10_PER_TICK` / `ACCEL_GAIN_X10_PER_TICK` | `12` / `55` | 풀악셀 시 `0 → 100%` 도달 약 **3.0초** |
| `ENGINE_BRAKE_X10_PER_TICK` / `ENGINE_DRAG_DIVISOR` | `28` / `350` | 악셀 해제 시 속도 비례 항력 + 엔진 브레이크로 약 **5.0초** 자연 감속 |
| `BRAKE_DECEL_X10_PER_TICK` | `260` (≥850 시 `2배`) | 브레이크 ≥ 20‰ 시 브레이크 오버라이드 적용, 풀브레이크 약 **0.4초** 정지 |

### 3-1. 폐루프(PI) 속도 제어 모드 — 개루프와 동일 목표로 비교

개루프는 듀티(%)만 고정하고 실제 바퀴 속도를 보지 않으므로 전압(8V/9V)이나 마찰(그리스 전/후)에 따라 출발 실패 ~ 큰 속도 편차가 발생합니다. 폐루프는 엔코더 RPM 피드백으로 듀티를 실시간 조절하여 **같은 페달 = 같은 속도**를 유지합니다.

```text
가상 속도 spd (0..10000, 위 가감속 모델 그대로)
  → 개루프 듀티 곡선 40..80 %        ─┬─ 개루프: 이 듀티를 그대로 출력 (±2%/20 ms 램프)
                                      └─ 폐루프: 목표 RPM = 6.5 × (듀티 − 22)
                                                (30% → 192, 60% → 270, 100% → 376 RPM)
  폐루프 duty = 피드포워드(같은 모델) + Kp·오차 + ∫Ki·오차  (전부 정수 milli-% 연산, FPU 불필요)
  → 정지 출발 시 kick(80%, 최대 300 ms, 최신 20 ms 샘플 ≥ 2 counts 또는 RPM ≥ 10 감지 시 즉시 종료;
     0.5 s 정체 시 재시도, 최대 5회)
  → 바퀴가 풀리는 순간(정지 → 회전) 적분값 0으로 초기화 (출발 오버슈트 방지)
  → 목표보다 5% 이상(최소 10 RPM) 빨라지면(= 부하 해제) 양(+)의 적분값을 20 ms마다 절반으로 감소
     (부하 해제 시 급발진 방지)
  → 상승만 4%/20 ms 제한, 하강은 즉시 → 0..80% 클램프 → L298N
```

| 파라미터 (`motor_actuators.h`) | 값 | 의미 |
|---|---:|---|
| `PI_FF_BIAS_PCT` / `PI_FF_MPCT_PER_RPM` | `22%` / `0.154 %/rpm` | 모터 모델 = 목표 RPM 환산식 = 피드포워드 (`rpm ≈ 6.5 × (duty − 22)`) |
| `PI_KP_X1000` / `PI_KI_X1000` | `0.04 %/rpm` / `0.15 %/(rpm·s)` | 비례·적분 게인 (D항 미사용: 100 ms 윈도우 ~1.4 RPM 양자화 노이즈 증폭 방지) |
| `PI_I_LIMIT_PCT` | `±40%` | 적분 상한 + 포화 방향 적분 정지(조건부 적분 anti-windup) |
| `PI_SLEW_PCT_PER_TICK` | `4% / 20 ms` | 듀티 상승 슬루율 제한 (하강은 즉시 반영) |
| `PI_OVERSPEED_PCT` / `PI_OVERSPEED_MIN_RPM` | `5%` / `10 RPM` | 부하 해제(과속) 판정: 목표 대비 초과량이 둘 중 큰 값을 넘으면 |
| `PI_I_DUMP_SHIFT` | `1` (÷2 / 20 ms) | 과속 중 양(+)의 적분값 감소율 (약 100 ms 안에 거의 0) |
| `KICK_PCT` / `KICK_MAX_TICKS` | `80%` / `15` (300 ms) | 정지 마찰 돌파용 출발 펄스 |
| `KICK_RETRY_TICKS` / `KICK_MAX_RETRIES` | `25` (500 ms) / `5` | kick 후 정지 지속 시 재시도 제한 |
| `ENC_WINDOW_SAMPLES` | `5` (100 ms) | 슬라이딩 윈도우 RPM 계측 (분해능 약 1.4 RPM) |

> **출발 시 적분 초기화 효과**: 정지 마찰을 이기느라 쌓인 적분값을 바퀴가 풀리는 순간 `0`으로 초기화하여, 초기 실험에서 최대 95%까지 발생하던 출발 오버슈트를 14% 이하로 낮추고 출발 시간을 0.10~0.20 s로 안정화했습니다([실험 기록](../docs/experiment/README.md)).

> **부하 해제 시 적분 감소 효과 (적분 Wind-up)**: 주행 중 바퀴에 마찰을 걸면 적분값이 듀티를 상한 80%까지 끌어올리고, 마찰을 떼도 그 값이 Ki 속도로만 천천히 빠져 바퀴가 급발진하듯 튀었습니다. 기존 anti-windup(적분 상한·포화 중 적분 정지)은 포화 **이전**에 정상적으로 쌓인 값은 막지 못합니다. 과속(= 부하 해제) 감지 시 적분값을 빠르게 비우도록 바꿔 오버슈트를 **42% → 17%**, 목표 초과 시간을 **2.4 s → 1.1 s**로 줄였고, 마찰을 버티는 최대 듀티(80%)는 그대로 유지했습니다([실험 기록 5절](../docs/experiment/README.md#5-부하-해제-시-급발진-pi-적분-wind-up), [원리·코드 설명](../docs/experiment/pi_windup_fix.md)).

### 3-2. 걸림 / 엔코더 고장 보호 및 안전 인터록 (두 모드 공통)

- **걸림 / 엔코더 고장 (`STALL_FAULT`)**: **듀티 ≥ `60%`(`STALL_FAULT_PCT`)인데 엔코더 움직임이 2.0초(`STALL_FAULT_TICKS = 100`) 동안 없으면** 모터를 차단하고 래치합니다. **악셀을 떼면** 해제되며, `0x200` `flags` bit1 → 텔레메트리 `0x20` → 대시보드(`STALL/ENCODER FAULT`)·계기판(빨간 `STALL` 표시등)·CSV(`stall_fault`)로 전파됩니다.
- **브레이크(≥ 20‰) 또는 목표 < 15‰**: 폐루프에서 듀티를 즉시 `0`으로 차단하고 PI 상태(적분·kick)를 초기화합니다(후진 미구동, 코스팅).
- **Motor ECU 상태 전이 (`LOCKED` / `RUN` / `CUT`)**:
  - **`LOCKED`**: 시동 OFF(`ECU_OFF`) 또는 300 ms CAN 무수신 → 모터 정지, 조향 위치 고정, `0x200` 중단
  - **`RUN`**: `0x050` 수신 && `motor_enable = 1` && 로컬 `B1` 미활성 → 50 Hz 구동 + 서보 추종 + 10 Hz `0x200` 송신
  - **`CUT`**: `motor_enable = 0` 또는 `B1` 로컬 E-Stop → 구동 모터 즉시 차단, 시동 ON 동안 조향 유지 (`0x050 motor_enable = 1` 수신 시 `B1` 해제)
- **모드 전환 이중 확인**: `Input_Controller`와 `Motor_Controller` 양쪽 모두 정지 상태(`|RPM| < 5`, 출력/가상 속도 0)일 때만 개루프 ↔ 폐루프 전환을 허용하며, `RUN` 이탈 시 즉시 개루프로 복귀합니다.

---

## 4. 앞바퀴 조향 서보 매핑 및 슬루율 제어

차량 앞바퀴 조향 링크의 기구적 비대칭을 보정하기 위해 좌·중앙·우 기준 펄스 폭을 개별 정의하고, `SERVO_SLEW_US = 35 μs / 20 ms` (`1750 μs/s`)로 추종 속도를 제한합니다.

<p align="center">
  <img src="images/steering_servo_mapping.png" alt="조향 서보모터 펄스 매핑 및 슬루율 응답 특성" width="95%" />
</p>

> 위 그림의 `0x101` 표기는 리팩터링 이전 ID이며, 최신 펌웨어의 조향 CAN ID는 **`0x102` (`WHEEL_STEER`)**입니다.

- **기본 캘리브레이션**: 좌 끝 `1280 μs` · 중앙 `1850 μs` · 우 끝 `2280 μs` · 절대 클램프 `700 ~ 2300 μs`
- **시동 연동 동작**: 시동 ON(`s_ecu_state != ECU_OFF`) 상태에서만 `0x102` 조향 지령을 반영하며, `ECU_OFF` 또는 CAN 워치독 만료 시 `MotorActuators_HoldSteering()`으로 현재 각도를 고정합니다.
- **실시간 UART2 트림 및 디버그 키** (`115200 8N1`, 시동 ON 시 즉시 반영):
  - `,` / `.`: 조향 중심 트림 `-10 μs` / `+10 μs` 미세 조정 (범위 `±300 μs`)
  - `c` / `C`: 트림 오프셋 `0 μs` 초기화
  - `SPACE` / `x` / `X`: 구동 모터 즉시 정지

---

## 5. FreeRTOS 파이프라인 및 모듈 구조

<p align="center">
  <img src="images/motor_rtos_pipeline.png" alt="Motor_Controller FreeRTOS 태스크 및 타이머 파이프라인" width="95%" />
</p>

> 위 다이어그램은 개루프 기반 초기 버전 기준이며, 최신 펌웨어의 정확한 CAN ID(`0x101` 브레이크 · `0x102` 조향 · `0x103` 악셀)와 폐루프 PI·`0x200` DLC 8 구성은 아래 표를 따릅니다.

### FreeRTOS 태스크 및 시스템 설정
- **클럭 & CAN1**: `64 MHz` (`PCLK1 = 32 MHz`), `CAN1 = 500 kbps` (`Prescaler 4`, `Sync 1 + BS1 12 + BS2 3 = 16 TQ`, Sampling Point **81.25 %**)
- **FreeRTOS 커널**: Preemptive, Tick `1000 Hz`, `heap_4`, 스택 오버플로 검사(모드 2) + 힙 부족 훅 시 즉시 `emergency_hardware_halt()`

| 태스크명 | 우선순위 | 주기 / 트리거 | 스택 | 주요 역할 |
|---|---:|---|---:|---|
| `CanRxDispatchTask` (`CanRx`) | **3 (최고)** | Event (`s_canRxQueue`, 24-슬롯) | 256 W | `0x050`, `0x101`~`0x103` CAN 프레임 수신·파싱 및 시동/비상/모드 상태 분배 |
| `DriveControlTask` (`DriveCtl`) | **3 (최고)** | 20 ms (`50 Hz`, `vTaskDelayUntil`) | 256 W | `TIM2` 엔코더 샘플링(100 ms 윈도우), `B1` 로컬 E-Stop, UART 트림 키, 300 ms CAN 워치독, 주행 모드 전환, 개루프/폐루프 PI(`TIM4`), 걸림 고장 감시, 서보 슬루(`TIM3`) |
| `EncoderFeedbackTask` (`EncDiag`) | **2** | 100 ms (`10 Hz`, `vTaskDelayUntil`) | 256 W | 시동 ON & CAN 정상 시 `0x200`(DLC 8) 피드백 송신, `LD2` 점멸, 400 ms `[MOTOR_ECU]` 로그 출력 |

### 소스 모듈 구조 (`Core/`)

| 파일 | 역할 |
|---|---|
| `Core/Inc/can_proto.h` | `Input_Controller`와 100% 동일한 공용 CAN 프레임/상태 프로토콜 |
| `Core/Inc/motor_actuators.h`, `Core/Src/motor_actuators.c` | 조향 서보(`TIM3`) 비대칭 매핑·트림·슬루율, 종방향 동역학, `L298N` PWM(`TIM4`) 개루프 램프 / 폐루프 PI·피드포워드·kick·걸림 보호, `TIM2` 엔코더 RPM 계측 |
| `Core/Inc/motor_can.h`, `Core/Src/motor_can.c` | `CAN1`(500 kbps, 81.25% SP) 초기화, RX FIFO0 인터럽트 → 24-슬롯 큐 적재, `0x200`(DLC 8) 피드백 송신 |
| `Core/Inc/uart_log.h`, `Core/Src/uart_log.c` | FreeRTOS 뮤텍스 기반 `USART2` 텔레메트리 로거 |
| `Core/Inc/motor_controller.h`, `Core/Src/motor_controller.c` | 시동/워치독 인터록, `B1` 로컬 E-Stop, UART 트림, 3개 태스크 조율 및 RTOS 안전 정지 훅 |
| `Core/Src/main.c`, `Core/Src/stm32f1xx_it.c`, `Core/Src/stm32f1xx_hal_msp.c` | 클럭(64 MHz)·타이머(`TIM2/3/4`)·GPIO·CAN1·USART2 초기화 및 예외 폴트 즉시 차단(`fault_safe_halt`) |

---

## 6. CAN 통신 및 안전 동작 요약

| CAN ID | 방향 | 역할 및 안전 동작 |
|---|---|---|
| `0x050` (`ECU_STATUS`, DLC 4) | RX | `ECU_OFF` 수신 시 전체 잠금(`LOCKED`); `motor_enable == 0` 시 구동 즉시 차단(`CUT`); `motor_enable == 1` 수신 시 로컬 `B1` E-Stop 해제; `flags` bit3 `ECU_FLAG_SPEED_MODE` = 폐루프 요청(정지 시 전환) |
| `0x101` (`PEDAL_BRAKE`, DLC 4) | RX | 브레이크 답력(`0..1000‰`) 반영; `EMERGENCY` 플래그(bit0) 수신 시 시동 상태 무관 즉시 모터 정지 |
| `0x102` (`WHEEL_STEER`, DLC 4) | RX | **시동 ON(`ecu_state != OFF`)** 상태에서만 앞바퀴 조향 목표 갱신 (`-1000..+1000‰`) |
| `0x103` (`PEDAL_ACCEL`, DLC 4) | RX | `ECU_RUN` 상태에서 악셀 답력(`0..1000‰`) 반영 (미입력 시 엔진 브레이크 감속) |
| `0x200` (`MOTOR_FEEDBACK`, DLC 8) | TX | 시동 ON & CAN 워치독 정상 시 **100 ms**마다 `rpm_x10`, `pwm_pct`, `steer_pct`, `servo_us`, `flags`(bit0 = 실제 폐루프 동작 중, bit1 = 걸림/엔코더 고장 차단), `target_rpm_div2`(목표 RPM / 2) 역전송 |

### UART2 텔레메트리 출력 예시 (400 ms 주기)
```text
[MOTOR_ECU] can=OK ecu=RUN en=1 mode=PI | W=+325(1989us) | A=640 B=0 spd=640‰(PWM 41%) | rpm=190 tgt=192 | rx(S=142 W=85 A=90 B=12)
```

---

## 7. 빌드 및 플래싱

```bash
# 1. 펌웨어 빌드 (.elf / .bin 생성)
make -C Motor_Controller -j4

# 2. ST-LINK 플래싱 (Makefile 기본 시리얼: 066AFF504857788667213632)
make -C Motor_Controller flash

# 다른 보드 시리얼을 사용하는 경우
make -C Motor_Controller flash STLINK_SERIAL=<YOUR_STLINK_SERIAL>

# 빌드 산출물 정리
make -C Motor_Controller clean
```

> 직접 `st-flash` 실행 예시:
> ```bash
> st-flash --reset --serial 066AFF504857788667213632 write Motor_Controller/build/Motor_Controller.bin 0x08000000
> ```
