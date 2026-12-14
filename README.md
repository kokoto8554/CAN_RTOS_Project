# CAN_RTOS_Project

> **FreeRTOS 및 CAN 기반 차량 ECU 통합 제어 테스트벤치**  
> **Jetson Orin Nano + Dual STM32F103RB (FreeRTOS) + CAN 2.0A (500 kbps) + PySide6/QML 계기판**  
> 레이싱 휠·페달(`PXN V9 Gen2`) 입력을 Jetson에서 3채널 분리 USB 패킷으로 송신하고, `Input_Controller` ECU가 시동·이중접점 비상정지(NC/NO) 안전 게이트를 거쳐 CAN 버스로 `Motor_Controller` ECU에 전달함으로써 앞바퀴 조향 서보(`MG996R`)와 뒷바퀴 엔코더 DC 모터(개루프 / 폐루프 PI)를 실시간으로 제어합니다.

- **팀명**: YES, We CAN — 김경태(팀장), 김태환, 박상현
- **발표 자료**: [`발표 자료.pdf`](발표%20자료.pdf)
- **실험 기록**: [`docs/experiment/README.md`](docs/experiment/README.md) (개루프 vs 폐루프 PI 비교 로그·그래프)

<p align="center">
  <img src="docs/images/hero_system_overview.jpg" alt="CAN_RTOS_Project 전체 하드웨어 테스트벤치 구성도" width="94%" />
</p>

---

## 1. 전체 시스템 아키텍처

실제 차량의 분산 ECU 구조를 **3-노드(`Jetson Orin Nano ↔ Input ECU ↔ Motor ECU`) 실시간 제어 테스트벤치**로 축소 구현했습니다. 각 노드는 독립된 역할을 수행하며, 7개의 FreeRTOS Task(우선순위 3단계)와 다중 Fail-Safe 인터록이 전체 통신과 구동을 일관되게 통제합니다.

<p align="center">
  <img src="docs/images/system_architecture.png" alt="CAN_RTOS_Project 전체 시스템 아키텍처" width="98%" />
</p>

### 핵심 설계 포인트
- **시동 연동 CAN 게이트 (`Ignition-Gated CAN`)**: 시동 OFF(`ECU_OFF`) 상태에서는 `Input_Controller`가 종료 신호 1회 송신 후 모든 CAN 송신을 중단하고 잔여 메일박스를 Abort하여 버스 무통신과 액추에이터 잠금을 보장합니다.
- **채널 분리 비동기 전송**: 휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`)을 독립 6바이트 프레임으로 분리해 변화된 채널만 최소 10 ms 간격(최대 100 Hz)으로 즉각 반영하고, 유휴 시 25 Hz Keepalive로 링크를 감시합니다.
- **개루프 동역학 & 폐루프(PI) 속도 제어**: `Motor_Controller`의 50 Hz 제어 루프에서 실차형 가감속(가속 약 3.0 s, 엔진 브레이크 약 5.0 s, 급제동 약 0.4 s)을 연산하며, 정지 상태에서 **개루프 ↔ 폐루프(PI + 피드포워드 + 출발 kick)** 모드를 전환할 수 있습니다.
- **실시간 양방향 텔레메트리 & 계기판**: `Motor_Controller`가 `TIM2` 엔코더 RPM·PWM·모드·고장 상태를 `CAN 0x200`(10 Hz)으로 역전송하고, `Input_Controller`가 바이너리 `'T'` 프레임(20 Hz)으로 Jetson에 올려 터미널 TUI 대시보드, PySide6/QML 계기판(`gauge_app.py`), CSV 주행 로그로 연동합니다.

---

## 2. 서브시스템 구성

| 모듈 / 문서 | 플랫폼 / 구성 | 핵심 역할 | 주요 인터페이스 |
|---|---|---|---|
| [**`Jetson_Controller`**](Jetson_Controller/README.md) | Jetson Orin Nano / Linux<br>Python 3 (`gauge_app.py`만 `PySide6`) | `PXN V9 Gen2` 입력 정규화·BOS 인터록, USB 3채널 송신, 25 Hz TUI 대시보드, PySide6/QML 계기판, 자동 프로파일 시험·CSV 로깅 | USB HID (`/dev/input/js0`)<br>USB UART (`115200 8N1`)<br>UDP (`127.0.0.1:47800`) |
| [**`Input_Controller`**](Input_Controller/README.md) | `NUCLEO-F103RB`<br>FreeRTOS (4 Tasks) | 물리 시동(`BTN0`)·재시작(`BTN1`)·진단(`BTN2`)·3색 LED, 이중접점 E-Stop(NC/NO) 진단, ECU FSM, 주행 모드 승인, USB↔CAN 게이트웨이 | USB CDC UART2 (`PA2/PA3`)<br>CAN1 (`PA11/PA12`, 500 kbps) |
| [**`Motor_Controller`**](Motor_Controller/README.md) | `NUCLEO-F103RB`<br>FreeRTOS (3 Tasks) | 앞바퀴 조향 서보(`TIM3`, `MG996R`), 뒷바퀴 `L298N` DC 모터(`TIM4`), `TIM2` 엔코더 RPM 계측, 개루프/폐루프(PI) 제어, 300 ms CAN 워치독, 걸림 보호 | CAN1 (`PA11/PA12`, 500 kbps)<br>TIM2 / TIM3 / TIM4 |
| [**`can/can_rtos.dbc`**](can/can_rtos.dbc) | CAN DBC + `can/test_dbc.py` | 5종 CAN 메시지·신호·주기·타임아웃 표준 정의 및 C 구조체 바이트 정합성 검증 | SavvyCAN / CANoe / `cantools` |
| [**`docs/experiment`**](docs/experiment/README.md) | CSV 로그 6건 · 그래프 11건 | 전원(8V/9V)·그리스 전/후 조건별 개루프 vs 폐루프(PI) 비교 실험 결과 | `compare_profile.py`, `series_summary.py` |

<p align="center">
<table>
  <tr>
    <td align="center" width="33%">
      <a href="Jetson_Controller/README.md">
        <img src="Jetson_Controller/images/jetson_cockpit_hardware.jpg" alt="Jetson_Controller" width="100%" /><br/>
        <b>1. Jetson_Controller</b>
      </a><br/>
      <sub>휠·페달 입력 · USB 송신 · 계기판</sub>
    </td>
    <td align="center" width="33%">
      <a href="Input_Controller/README.md">
        <img src="Input_Controller/images/input_ecu_hardware.jpg" alt="Input_Controller" width="100%" /><br/>
        <b>2. Input_Controller</b>
      </a><br/>
      <sub>시동 · 이중접점 E-Stop · CAN 게이트</sub>
    </td>
    <td align="center" width="33%">
      <a href="Motor_Controller/README.md">
        <img src="Motor_Controller/images/motor_ecu_hardware.jpg" alt="Motor_Controller" width="100%" /><br/>
        <b>3. Motor_Controller</b>
      </a><br/>
      <sub>조향 서보 · L298N PI 구동 · 엔코더</sub>
    </td>
  </tr>
</table>
</p>

---

## 3. CAN 2.0A 통신 프로토콜 (500 kbps)

두 STM32 보드는 동일한 공용 헤더(`Core/Inc/can_proto.h`)를 공유하며, **Standard 11-bit ID 중재 우선순위 원칙(`상태 > 멈춤 > 방향 > 가속 > 모니터링`)**에 따라 ID를 배치했습니다.

- **비트 타이밍 (두 보드 동일)**: `PCLK1 = 32 MHz`, `Prescaler = 4` (`1 TQ = 125 ns`), `Sync 1 + BS1 12 + BS2 3 = 16 TQ` (`2 µs`) → **500 kbps**, **Sampling Point = `(1 + 12) / 16 = 81.25 %`** (권장 범위 75~87.5 %)
- **긴급 프레임 우선 송신**: `Input_Controller`는 `TransmitFifoPriority = ENABLE` 설정을 사용하며, 상태 전환(`0x050`), 비상 브레이크(`0x101`), 악셀 차단(`0x103 = 0`) 시 `xQueueSendToFront()`로 송신 큐 맨 앞에 삽입합니다.

<p align="center">
  <img src="docs/images/can_protocol_map.png" alt="CAN 페이로드 바이트 배치" width="96%" />
</p>

### CAN 메시지 정의 (`can/can_rtos.dbc`)

| ID | 메시지 | 송신 → 수신 | DLC | 송신 방식 | 주기 / 최소 간격 | 수신 타임아웃 | 주요 신호 |
|---|---|---|---:|---|---|---|---|
| `0x050` | `ECU_STATUS` | Input → Motor | 4 | 주기 + 이벤트 | 50 ms, 상태·모드 변화 시 즉시 | 300 ms | `EcuState`, `MotorEnable`, `JetsonLinkOk`, `HwEstopActive`, `JetsonEstop`, `SpeedMode`, `AliveCnt` |
| `0x101` | `PEDAL_BRAKE` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (≥ 10 ms) | 300 ms | `BrakePct` (0.1 %), `Emergency`, `Seq` |
| `0x102` | `WHEEL_STEER` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (≥ 10 ms) | 300 ms | `SteerPct` (0.1 %, 부호), `MotorEnable`, `Seq` |
| `0x103` | `PEDAL_ACCEL` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (≥ 10 ms) | 300 ms | `AccelPct` (0.1 %), `MotorEnable`, `Seq` |
| `0x200` | `MOTOR_FEEDBACK` | Motor → Input | 8 | 주기 | 100 ms | 300 ms | `Rpm` (0.1 rpm, 부호), `PwmPct`, `SteerPct`, `ServoUs`, `SpeedModeActive`, `StallFault`, `TargetRpm` (2 rpm) |

- **DBC ↔ C 구조체 검증**: `python3 can/test_dbc.py`로 `can_proto.h`의 실제 packed 구조체 바이트와 `can/can_rtos.dbc` 디코딩 일치 여부를 검증할 수 있습니다(호스트 `gcc` 필요, `cantools` 설치 시 교차 검증).
- Jetson ↔ `Input_Controller` 간 6바이트 USB 분리 프레임(`'W'`/`'A'`/`'B'`/`'S'` 및 역방향 `'T'`) 상세는 [`Jetson_Controller/README.md`](Jetson_Controller/README.md#3-usb-3채널-분리-패킷-프로토콜-115200-8n1)를 참고하세요.

---

## 4. 다중 안전(Fail-Safe) 방어 아키텍처

단일 지점 장애(USB 끊김, 페달 오조작, 비상정지 배선 단선·단락, CAN 단절, 바퀴 걸림·엔코더 고장, MCU HardFault)가 발생해도 구동부가 폭주하지 않도록 4개 계층에 독립적인 보호 장치를 배치했습니다.

<p align="center">
  <img src="docs/images/safety_fail_safe_layers.png" alt="4단계 다중 안전 방어 아키텍처" width="98%" />
</p>

| 계층 | 주요 보호 기능 |
|---|---|
| **1. Jetson** | Brake Override(브레이크 ≥ 5% 시 악셀 0 강제), USB 휠 단절 시 안전 정지 4회 버스트, `SPACE` 소프트웨어 E-Stop, 종료 시 정지 3회 버스트 |
| **2. Input ECU** | 이중접점 E-Stop(NC/NO 단선·단락 `FAULT` 진단, NC 개방 0 ms 즉시 차단), 재시작 래치(`WAIT_RESTART` → `BTN1`/`'r'`), 시동 OFF 시 CAN 무통신, USB 500 ms 무응답 비상제동 |
| **3. CAN Bus** | `0x050` 최우선 중재 ID + `0x101` 브레이크 우선 배치, 긴급 `xQueueSendToFront()`, 미응답 메일박스 3 ms Abort, `300 ms` 수신 타임아웃 감시 |
| **4. Motor ECU** | `LOCKED`/`RUN`/`CUT` 상태 관리, `300 ms` CAN 워치독, 보드 `B1(PC13)` 로컬 E-Stop, **걸림/엔코더 고장 차단(듀티 ≥ 60% 무회전 2초)**, HardFault·스택 오버플로 시 즉시 하드웨어 차단 |

---

## 5. 트러블슈팅 및 실험 요약 (개루프 vs 폐루프 PI)

초기 개루프 주행에서 **정지 마찰 편차로 인해 PWM 40%에서 출발할 때도 있고, 66~67%까지 멈춰 있다가 급발진하는 문제**가 발생했습니다. 이를 해결하기 위해 ① 전원 전압(8V → 9V), ② 그리스(윤활제), ③ **폐루프 PI 속도 제어(+ 피드포워드 + 80% 출발 kick + 이탈 시 적분 초기화)**를 적용해 4가지 조건에서 비교 실험을 수행했습니다.

<p align="center">
  <img src="docs/experiment/figures/07_series_summary.png" alt="조건별 개루프 vs 폐루프 PI 요약" width="96%" />
</p>

| 비교 항목 | 개루프 (Duty 고정) | 폐루프 PI (목표 RPM 고정) |
|---|---|---|
| **출발 신뢰성** | 악셀 30%·그리스 후 조건에서 4회 중 2회 출발 실패 | 모든 조건에서 **0.10 ~ 0.20 s** 내 출발 |
| **외란(전압·마찰) 대응** | 조건에 따라 30%에서 **출발 실패 ~ 306 RPM**으로 변동 | 듀티를 40~48%로 자동 보정해 목표 RPM 유지(**191~192** / 270 / 376) |
| **최고 속도** | 더 빠름 (악셀 100% 최대 **536 RPM**) | 목표 RPM 수준으로 제어·제한 (**383 ~ 395 RPM**) |
| **저속 안정성** | 듀티가 고정되어 속도 변화가 비교적 일정 | 엔코더 분해능(~1.4 RPM)과 PI 보정이 겹쳐 미세 흔들림 존재 |

### 부하 해제 시 급발진: PI 적분 Wind-up

<p align="center">
  <img src="docs/experiment/figures/12_pi_windup_fix.png" alt="PI 적분 Wind-up으로 인한 급발진 해결" width="96%" />
</p>

PI 주행 중 바퀴에 걸린 마찰을 떼는 순간, 마찰을 버티느라 상한(80%)까지 쌓인 적분값이 남아 속도가 목표보다 **42 %** 튀었습니다. 과속(= 부하 해제) 감지 시 적분값을 20 ms마다 절반으로 비우도록 수정해 오버슈트를 **17 %**, 목표 초과 시간을 **2.4 s → 1.1 s**로 줄였고, 마찰 대응력(최대 듀티)은 유지했습니다. PID 원리와 수정 전/후 코드는 [`docs/experiment/pi_windup_fix.md`](docs/experiment/pi_windup_fix.md)에 정리했습니다.

> 세부 실험 데이터(CSV 8건)와 12종 그래프는 [`docs/experiment/README.md`](docs/experiment/README.md) 및 [`발표 자료.pdf`](발표%20자료.pdf)를 참고하세요.

---

## 6. 실시간 대시보드 및 하드웨어 배선도

<p align="center">
  <img src="Jetson_Controller/images/dashboard_preview.png" alt="Jetson_Controller 실시간 터미널 대시보드" width="92%" />
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <a href="Input_Controller/README.md">
        <img src="Input_Controller/Input_Controller_배선도.png" alt="Input_Controller 배선도" width="100%" /><br/>
        <sub><b>Input_Controller 배선도</b> (버튼 · LED · 이중접점 E-Stop)</sub>
      </a>
    </td>
    <td align="center" width="50%">
      <a href="Motor_Controller/README.md">
        <img src="Motor_Controller/Motor_Controller_배선도.png" alt="Motor_Controller 배선도" width="100%" /><br/>
        <sub><b>Motor_Controller 배선도</b> (서보 · L298N · LM2596 · 엔코더)</sub>
      </a>
    </td>
  </tr>
</table>

---

## 7. 주요 하드웨어 구성 (BOM)

| 분류 | 부품 / 모델 | 수량 | 용도 |
|---|---|---:|---|
| **호스트 제어기** | NVIDIA `Jetson Orin Nano` (또는 Linux PC) | 1 | 휠·페달 입력 처리, USB 3채널 송신, 대시보드·계기판·로깅 |
| **입력 장치** | `PXN V9 Gen2` 레이싱 휠 & 페달 | 1 | 조향(`#0`), 악셀(`#2`), 브레이크(`#5`), MODE 버튼(`#12`) |
| **마이크로컨트롤러** | ST `NUCLEO-F103RB` (`STM32F103RBT6`) | 2 | `Input_Controller` ECU / `Motor_Controller` ECU |
| **CAN 통신** | CAN 트랜시버 모듈 (3.3 V 호환, 120 Ω 종단) | 2 | 두 STM32 간 500 kbps 차동 통신 (`PA11/PA12`) |
| **안전 입력/표시** | 비상정지 스위치(NC+NO), 버튼 3종, LED 3종 + 330 Ω | 1식 | 시동·재시작·진단·비상정지·배선 단선/단락 감시 |
| **구동 & 조향** | `L298N` 드라이버, `JGA25-370` 엔코더 모터, `MG996R` 조향 서보 | 각 1 | 뒷바퀴 구동·엔코더 RPM 계측, 앞바퀴 조향 |
| **전원부** | DC 파워서플라이 (8.0 ~ 9.0 V), `LM2596` 강압 모듈 (5.0 V) | 각 1 | 모터 8~9 V 공급, 서보 전용 5.0 V 분리 공급(공통 GND) |

---

## 8. 빠른 시작 가이드

### 1) STM32 펌웨어 빌드 및 플래싱
```bash
# Input_Controller 빌드 & 플래싱
make -C Input_Controller -j4
make -C Input_Controller flash

# Motor_Controller 빌드 & 플래싱
make -C Motor_Controller -j4
make -C Motor_Controller flash
```
> 보드 ST-LINK 시리얼이 다를 경우 `STLINK_SERIAL=<시리얼>`을 함께 지정합니다.

### 2) 테스트, 컨트롤러 및 계기판 실행
```bash
# 1. 단위 테스트 (21개) 및 DBC 정합성 검증
python3 -m unittest discover -s Jetson_Controller -p "test_*.py" -v
python3 can/test_dbc.py

# 2. 주행 컨트롤러 실행 (ST-LINK 시리얼 기반 포트 자동 탐색)
cd Jetson_Controller
python3 drive_controller.py

# 3. PySide6/QML 실시간 계기판 실행 (별도 터미널, 최초 1회 PySide6 설치 필요)
python3 gauge_app.py --fullscreen

# 4. 개루프 vs 폐루프 PI 자동 비교 시험 (CSV 자동 저장)
python3 drive_controller.py --profile step --profile-repeat 1
```

### 3) 안전한 시동·주행·복귀 절차
1. **전원 및 배선 확인**: 공통 GND, `LM2596` 5.0 V 서보 전원, CAN H/L(120 Ω 종단), 비상정지 해제 상태를 확인합니다.
2. **시동 인가 (`OFF → RUN`)**: `Input_Controller` 빨강 버튼(`BTN0`) 또는 Jetson 터미널 `p` 키를 누릅니다. 빨강·초록 LED와 `LD2`가 켜지면 주행 가능합니다.
3. **주행 모드 전환 (`OPEN ↔ PI`)**: 정지·악셀 해제 상태에서 `m` 키 또는 핸들 `MODE` 버튼을 눌러 개루프와 폐루프 PI 모드를 전환합니다.
4. **비상정지 복귀**: 비상정지 스위치를 눌렀다가 돌려서 푼 뒤(`WAIT_RESTART`, 초록 LED 점멸), `BTN1`(초록 버튼) 또는 `r` 키를 눌러 정상 주행으로 복귀합니다.

---

## 9. 디렉토리 구조

```text
CAN_RTOS_Project/
├── README.md                                  # 프로젝트 전체 문서
├── 발표 자료.pdf                               # 최종 발표 자료 (팀 YES, We CAN)
├── can/
│   ├── can_rtos.dbc                           # CAN 2.0A 표준 DBC 정의
│   └── test_dbc.py                            # can_proto.h ↔ DBC 일치 검증 스크립트
├── docs/
│   ├── images/                                # 전체 아키텍처 · CAN 페이로드 · 안전 계층 이미지
│   └── experiment/                            # 개루프 vs 폐루프 PI 실험 README · CSV · 그래프
├── Jetson_Controller/                         # Python 3 휠·페달 컨트롤러 & PySide6 계기판
│   ├── README.md                              # Jetson 컨트롤러·계기판·시험 도구 상세 문서
│   ├── drive_controller.py                    # selectors 기반 메인 이벤트 루프
│   ├── wheel_reader.py                        # joydev 정규화 · 데드존 · BOS · 페일세이프
│   ├── serial_protocol.py                     # 6바이트 분리 패킷 · POSIX UART · 스트림 분리
│   ├── telemetry.py & dashboard.py            # 'T' 텔레메트리 디코더 · UDP · CSV · TUI
│   ├── gauge_app.py & qml/                    # PySide6 + QML 실시간 자동차 계기판
│   ├── drive_profile.py                       # --profile step / cruise 자동 시험 프로파일
│   ├── plot_log.py & compare_profile.py & series_summary.py  # 실험 그래프 생성 도구
│   ├── disturbance_analysis.py & release_overlay.py           # 부하 외란(마찰) 분석·그래프
│   ├── fake_telemetry.py                      # 하드웨어 없는 계기판 시뮬레이터
│   ├── config.py & controller_config.json     # 설정 모델 및 JSON 설정
│   ├── test_controller.py                     # 통합 단위 테스트 (24개)
│   └── images/                                # 정규화 곡선 · 패킷 구조 · 대시보드 이미지
├── Input_Controller/                          # STM32F103RB FreeRTOS 입력·안전 ECU
│   ├── README.md                              # Input ECU 상세 문서
│   ├── Input_Controller_배선도.png             # 하드웨어 배선도
│   ├── Makefile                               # arm-none-eabi-gcc 빌드 & st-flash 타겟
│   ├── Core/{Inc,Src}/                        # input_controller, safety_io, can_bus, can_proto, uart_log
│   └── images/                                # 상태머신 · RTOS 구조 · 이중접점 진단 이미지
└── Motor_Controller/                          # STM32F103RB FreeRTOS 구동·조향 ECU
    ├── README.md                              # Motor ECU 상세 문서
    ├── Motor_Controller_배선도.png             # 하드웨어 배선도
    ├── Makefile                               # arm-none-eabi-gcc 빌드 & st-flash 타겟
    ├── Core/{Inc,Src}/                        # motor_controller, motor_actuators, motor_can, can_proto, uart_log
    └── images/                                # RTOS 파이프라인 · 동역학 · 서보 매핑 이미지
```
