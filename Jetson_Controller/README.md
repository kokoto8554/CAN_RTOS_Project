# Jetson_Controller

> **외부 라이브러리 의존성 없는(Zero-Dependency) Python 3 레이싱 휠·페달 → USB 3채널 분리 컨트롤러** (계기판 `gauge_app.py`만 `PySide6`, 그래프 도구만 `matplotlib` 필요)  
> `PXN V9 Gen2` 레이싱 휠·페달의 Linux `joydev`(`/dev/input/js0`) 이벤트를 논블로킹으로 읽어 **휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`) 독립 6바이트 패킷**으로 직렬화한 뒤 USB CDC UART(`115200 8N1`)로 `Input_Controller`(STM32 FreeRTOS)에 전송하고, 역수신 `'T'` 텔레메트리(20 Hz)를 TUI 대시보드·PySide6/QML 계기판·CSV 로그로 연동합니다.

<p align="center">
  <img src="images/jetson_cockpit_hardware.jpg" alt="Jetson_Controller 하드웨어 및 데스크 구성 예시" width="90%" />
</p>

---

## 1. 핵심 기능 및 설계 특징

- **Zero-Dependency 순수 표준 라이브러리**: 컨트롤러 본체는 `os`, `fcntl`, `termios`, `selectors`, `struct`, `json`만으로 구현되어 Jetson Orin Nano / Linux에서 별도 `pip` 패키지 없이 즉시 실행됩니다.
- **이벤트 기반 논블로킹 멀티플렉싱 (`selectors`)**: 휠 입력(`js0`), STM32 텔레메트리 수신(`ttyACM*`), 키보드 단축키(`stdin`)를 단일 이벤트 루프(10 ms 타임아웃)에서 처리하며 25 Hz 실시간 TUI 대시보드를 렌더링합니다.
- **하드웨어 자동 탐색**:
  - 휠 장치: `/sys/class/input/js*`의 USB VID/PID(`36e6:4001`, `PXN V9 Gen2`) 자동 매칭
  - 시리얼 포트: `/dev/serial/by-id/*<stlink_serial>*`로 `Input_Controller` ST-LINK 포트를 자동 식별 (포트 번호 변경에 강건)
- **다중 소프트웨어 안전 인터록**:
  - **Brake Override System (BOS)**: 브레이크 ≥ `50‰` (`5.0%`) 시 악셀 명령을 즉시 `0‰`로 강제 차단
  - **USB 휠 단절 페일세이프**: `js0` 읽기 오류(`OSError`) 발생 시 `ESTOP + Accel=0 + Brake=1000 + Wheel=0` 안전 정지 버스트 4회 전송 후 종료
  - **안전 종료 버스트**: 정상 종료(`q`) 또는 `Ctrl+C` 시에도 안전 정지 버스트 3회 전송
- **바이너리 텔레메트리 → PySide6 계기판 & CSV 로그**: `Input_Controller`가 같은 USB UART로 보내는 `'T'` 텔레메트리(20 Hz)를 텍스트 로그와 분리(`RxStreamDemux`)·디코딩(`telemetry.py`)한 뒤, localhost UDP(JSON)로 별도 프로세스인 PySide6/QML 계기판(`gauge_app.py`)에 전달하고 필요 시 CSV로 기록합니다.

```text
[Input_Controller] ──(같은 USB UART: 텍스트 로그 + 바이너리 'T' 텔레메트리 20 Hz)──▶ [drive_controller.py]
   ├──▶ 25 Hz TUI 대시보드 (dashboard.py) & CSV 주행 로그 (telemetry.py)
   └──(UDP 127.0.0.1:47800, JSON)──▶ [gauge_app.py 계기판 (PySide6 + QML, 별도 프로세스)]
```

---

## 2. 입력 신호 정규화 · 데드존 · Brake Override (BOS)

`wheel_reader.py`는 Linux `joydev`의 16-bit signed 원시 값(`-32767 .. +32767`)을 임베디드 MCU가 부동소수점 연산 없이 처리할 수 있는 정수 퍼밀(`‰`, 0.1% 단위) 명령으로 변환합니다. 또한 연결 직후 Linux `joydev`가 합성 발행하는 초기 `JS_EVENT_INIT` 극단값(`±32767`)으로 인한 오조향을 필터링합니다.

<p align="center">
  <img src="images/signal_normalization_curves.png" alt="PXN V9 Gen2 입력 신호 정규화 및 Brake Override 특성 곡선" width="95%" />
</p>

| 채널 | `joydev` 축 / 버튼 | 원시 범위 | 출력 범위 | 기본 데드존 / 보정 |
|---|---|---|---|---|
| **조향 휠 (`W`)** | Axis `#0` (`ABS_X`) | `-32767` (좌) ~ `+32767` (우) | `-1000 .. +1000 ‰` | 중앙 데드존 `±2.0%`, `[b]` 키로 실시간 센터 오프셋 보정 |
| **악셀 페달 (`A`)** | Axis `#2` (`ABS_Z`) | `-32767` (해제) ~ `+32767` (풀) | `0 .. 1000 ‰` | 하단 `2.0%` / 상단 `1.0%` 데드존, 브레이크 ≥ `50‰` 시 `0` 강제 |
| **브레이크 (`B`)** | Axis `#5` (`ABS_RZ`) | `-32767` (해제) ~ `+32767` (풀) | `0 .. 1000 ‰` | 하단 `2.0%` / 상단 `1.0%` 데드존, E-Stop/단절 시 `1000` 강제 |
| **주행 모드 (`MODE`)** | Button `#12` | Press 이벤트 | `'S'` bit2 토글 | 개루프 ↔ 폐루프 PI 요청 토글 (정지 상태에서 ECU 승인) |

---

## 3. USB 3채널 분리 패킷 프로토콜 (`115200 8N1`)

단일 통합 패킷 대신 채널별 6바이트 독립 프레임을 사용하여, **변화된 채널만 최소 10 ms 간격(최대 100 Hz)으로 즉시 전송**하고 정지/유지 시에는 **40 ms 주기(25 Hz) Keepalive**로 `Input_Controller`의 500 ms 링크 감시를 충족합니다.

<p align="center">
  <img src="images/usb_split_packet_format.png" alt="USB 3채널 분리 패킷 프로토콜 구조" width="95%" />
</p>

> 위 그림 하단의 CAN ID 표기는 리팩터링 이전 기준이며, 최신 펌웨어(`can_proto.h`)는 **`'B' → 0x101`, `'W' → 0x102`, `'A' → 0x103`**으로 매핑되고 `'S'` 채널에 bit2(`0x04`, `SPEED_MODE_REQ`)가 포함되어 있습니다.

### 시스템 채널 (`'S'`, `0x53`) 비트마스크 정의

| 비트 | 16진수 | 심볼 | 의미 |
|---|---:|---|---|
| bit 0 | `0x01` | `SYS_FLAG_WHEEL_CONNECTED` | PXN V9 Gen2 USB 정상 연결 상태 |
| bit 1 | `0x02` | `SYS_FLAG_JETSON_ESTOP` | Jetson 소프트웨어 비상정지 활성 (`SPACE` 토글) |
| bit 2 | `0x04` | `SYS_FLAG_SPEED_MODE_REQ` | 폐루프(PI) 속도 모드 요청 (핸들 MODE 버튼 / `m` 토글). 레벨 신호이며 ECU가 **정지 상태에서만** 전환 |
| bit 4 | `0x10` | `SYS_CMD_PWR_ON` | 원격 시동 ON 요청 (`p` 키) |
| bit 5 | `0x20` | `SYS_CMD_PWR_OFF` | 원격 시동 OFF 요청 (`p` 키) |
| bit 6 | `0x40` | `SYS_CMD_RESTART` | 비상정지 해제 후 원격 재시작 요청 (`r` 키) |

### 역방향 텔레메트리 `'T'` (`Input_Controller → Jetson`)

같은 6바이트 형식을 쓰며, `[4]` 바이트는 seq 대신 **필드 ID**입니다. 50 ms마다 필드 `0..6` 총 7개(42 B, UART 뮤텍스 보호)를 한 번에 보내고, 마지막 `ECU`(ID 6) 필드가 스냅샷을 확정합니다. 텍스트 로그(`[INPUT_ECU] ...`)는 400 ms마다 출력되며, 텍스트에는 `0xAA`가 없으므로 `RxStreamDemux`가 두 스트림을 분리합니다.

| ID | 필드 | 값 |
|---|---|---|
| 0 | `RPM_X10` | 엔코더 출력축 RPM ×10 (**부호 유지**, 음수 = 후진) |
| 1 | `PWM_PCT` | 모터 PWM `-100 .. +100` % |
| 2 | `STEER` | 실제 CAN으로 전달된 조향 permille |
| 3 | `ACCEL` | 게이팅 후 악셀 permille |
| 4 | `BRAKE` | 게이팅 후 브레이크 permille |
| 5 | `TARGET_RPM_X10` | 폐루프 목표 RPM ×10 (개루프·정지 시 0, `0x200`의 2 RPM 단위) |
| 6 | `ECU` | 하위 바이트 = `EcuState_t`, 상위 바이트 = 플래그 (`0x01` 모터 허용, `0x02` `0x200` 수신 정상(300 ms 이내), `0x04` HW E-Stop, `0x08` Jetson E-Stop, `0x10` Motor ECU 실제 폐루프 동작 중, `0x20` 걸림/엔코더 고장 차단) |

`0x200`이 300 ms 이상 끊기면 RPM/PWM은 0으로 보내고 `0x02` 플래그를 내립니다(계기판에 `MOTOR LINK LOST` 표시).

---

## 4. 실시간 터미널 대시보드 & 단축키

`drive_controller.py`를 TTY 환경에서 실행하면 `dashboard.py`가 25 Hz 주기로 조향·악셀·브레이크 바 게이지, 16진수 패킷 바이트, 요청/실제 주행 모드(`OPEN`/`PI`), 및 `Input_Controller`로부터 역수신된 `[INPUT_ECU]`·`Telemetry` 상태를 한 화면에 표시합니다.

<p align="center">
  <img src="images/dashboard_preview.png" alt="Jetson_Controller 실시간 터미널 대시보드 화면" width="95%" />
</p>

### 실시간 단축키 (`TerminalKeyGuard`, Enter 입력 불필요)

| 키 | 동작 |
|---|---|
| `p` / `P` | `Input_Controller` 시동 **ON / OFF 토글** (최신 텔레메트리 상태 기반 자동 판별) |
| `r` / `R` | 물리 E-Stop 해제 후 **ECU 재시작** (보드 `BTN1` 초록 버튼과 동일) |
| `SPACE` | **Jetson E-Stop 토글** (활성 시 `Accel = 0`, `Brake = 1000‰`, `SYS_FLAG_JETSON_ESTOP` 송신) |
| `m` / `M` (또는 핸들 **MODE** 버튼 `#12`) | **주행 모드 요청 토글** (개루프 ↔ 폐루프 PI). 대시보드 `Drive` 줄에 요청/실제 모드 표시, 정지·악셀 해제 상태에서 전환 |
| `b` / `B` | 현재 핸들 위치를 **조향 0% 중앙점으로 즉시 보정** |
| `q` / `Q` | 안전 정지 버스트 3회 전송 후 종료 |

---

## 5. 모듈 및 설정 파일 구조

| 파일 | 역할 |
|---|---|
| `drive_controller.py` | 메인 진입점 — CLI 인자 파싱, `selectors` 논블로킹 이벤트 루프, 프로파일 실행, 안전 종료 처리 |
| `config.py` | `controller_config.json` 단일 로드용 불변 데이터클래스 (`AppConfig`, `InputConfig`, `SafetyConfig`, `SerialConfig`, `DashboardConfig`) |
| `wheel_reader.py` | Linux `joydev` 배치 읽기(32 이벤트 단위), 데드존·정규화, BOS/E-Stop/연결끊김 페일세이프, VID/PID 자동 탐색 |
| `serial_protocol.py` | 6바이트 분리 패킷 직렬화/역직렬화/체크섬, POSIX `termios` UART 드라이버, ST-LINK 포트 자동 탐색, 텍스트/`'T'` 스트림 분리(`RxStreamDemux`) |
| `dashboard.py` | 25 Hz TUI 대시보드 렌더링 및 `tty.setcbreak` 기반 논블로킹 키보드 가드(`TerminalKeyGuard`) |
| `telemetry.py` | 바이너리 `'T'` 텔레메트리 디코딩·스냅샷 조립, RPM→km/h 환산, 계기판 UDP(JSON) 송신, CSV 주행 로그(`TelemetryCsvLogger`) |
| `drive_profile.py` | `--profile step` 개루프 ↔ 폐루프 PI 자동 비교 시험, `--profile cruise` 부하 외란(마찰) 시험 시퀀스 및 운전자 개입/이상 시 즉시 중단 안전 로직 |
| `plot_log.py` | `--csv` 주행 로그 그래프화 (`matplotlib`): 페달·PWM 듀티·엔코더 RPM 시간축 정렬 |
| `compare_profile.py` | `--profile` CSV 로그 분석: 단계별 개루프/폐루프 겹친 그래프 및 정량 지표 표 생성 |
| `series_summary.py` | 조건별(전압·그리스) 여러 `--profile` 로그의 정상 상태 RPM·PWM 막대 비교 그래프 생성 |
| `disturbance_analysis.py` | 부하 외란(정속 주행 중 바퀴에 마찰을 걸었다 제거) 응답 분석: 이벤트 자동 검출, 개루프/폐루프별 RPM 처짐·제거 후 과속(오버슈트)·과속 지속 시간·정착 시간·PWM 와인드업 지표 및 겹친 그래프 |
| `release_overlay.py` | 두 `--profile cruise` 로그(수정 전/후)의 마찰 해제 구간을 겹친 그래프: 속도(목표 대비 %)·PWM 평균 + 최소~최대 범위, 이벤트별 최대 오버슈트 평균 표시 |
| `gauge_app.py`, `qml/` | 자동차 계기판 GUI (`PySide6` + QML: `Main.qml`, `Speedometer.qml`, `PedalBar.qml`, `SteeringIndicator.qml`) |
| `fake_telemetry.py` | 하드웨어 없이 계기판을 시험하는 가짜 텔레메트리 UDP 송신기 |
| `controller_config.json` | 휠/페달 축 매핑, 반전 여부, 데드존, BOS 임계값, ST-LINK 시리얼·보드레이트·Keepalive 주기, 계기판(`dashboard`) 설정 |
| `test_controller.py` | 설정·정규화·BOS·E-Stop·단절·패킷·채널 트리거·시동 토글·텔레메트리/UDP·프로파일 통합 단위 테스트 (21개) |

### 주요 설정 (`controller_config.json`)
```json
{
  "input": {
    "device": "/dev/input/js0",
    "vendor_id": "36e6",
    "product_id": "4001",
    "steering_axis": 0, "throttle_axis": 2, "brake_axis": 5,
    "mode_button": 12,
    "steering_deadzone_pct": 2.0,
    "pedal_bottom_deadzone_pct": 2.0,
    "pedal_top_deadzone_pct": 1.0
  },
  "safety": {
    "brake_override_enabled": true,
    "brake_override_threshold_permille": 50
  },
  "serial": {
    "port": "/dev/ttyACM0",
    "stlink_serial": "0669FF504857788667213946",
    "baudrate": 115200,
    "keepalive_hz": 25.0,
    "max_channel_hz": 100.0
  },
  "dashboard": {
    "udp_host": "127.0.0.1", "udp_port": 47800,
    "wheel_diameter_mm": 65.0, "final_drive_ratio": 1.0,
    "max_rpm": 400.0, "max_kmh": 5.0,
    "stale_timeout_ms": 500
  }
}
```

---

## 6. 실행 및 테스트 방법

### 주행 컨트롤러 실행
```bash
cd Jetson_Controller
python3 drive_controller.py
```

#### CLI 옵션
| 옵션 | 설명 |
|---|---|
| `-c`, `--config <PATH>` | 사용자 지정 JSON 설정 파일 경로 |
| `-p`, `--port <DEV>` | 시리얼 포트 수동 지정 (예: `-p /dev/ttyACM1`, 지정 시 ST-LINK 자동 탐색 우회) |
| `--baud <BPS>` | UART 보드레이트 재정의 (기본값 `115200`) |
| `--dry-run` | 시리얼 포트를 열지 않고 3채널 분리 패킷만 미리보기 |
| `--stream` | 대시보드 대신 송수신 16진수 패킷 및 `[INPUT_ECU]` 수신 로그를 스트림 출력 |
| `--duration <SEC>` | 지정 시간(초) 동안 실행 후 자동 안전 종료 (`0` = 무제한) |
| `--no-udp` | 계기판(`gauge_app.py`)으로의 텔레메트리 UDP 전달 끄기 (기본: 켜짐) |
| `--profile step` | **자동 계단 입력 시험**: `OPEN` → `PI` 블록마다 악셀 `30% / 60% / 100%`를 6 s씩, 사이에 브레이크 30% 1.5 s + 정지 2.5 s. `--csv` 자동 적용, 완료 후 자동 종료 |
| `--profile cruise` | **자동 부하 외란 시험**: `OPEN` → `PI` 블록마다 악셀 50% 고정, 워밍업 5 s 후 `LOAD`(3 s, 바퀴를 눌러 마찰) / `FREE`(6 s, 손 떼기)를 5회. 대시보드에 반전 강조 줄로 신호 표시, `LOAD` 시작 시 터미널 벨. 1회 약 100 s |
| `--profile demo` | **영상 촬영용 짧은 부하 시험**: `cruise`와 같지만 모드별 `LOAD`/`FREE` 2회. 개루프 블록이 끝나면 정지한 채 **운전자가 핸들 `MODE` 버튼 또는 `m` 키를 누를 때까지 대기**(시간 제한 없음) 후 PI 블록 진행. 로그는 `disturbance_analysis.py`·`release_overlay.py`로 그대로 분석 가능. 약 60 s + 대기 |
| `--profile-repeat N` | `OPEN`+`PI` 블록 쌍을 N회 반복 (기본 1, 1회 약 70 s) |
| `--csv [PATH]` | 텔레메트리 스냅샷(20 Hz)을 CSV로 기록. 경로 생략 시 `logs/drive_YYYYmmdd_HHMMSS.csv` (`logs/`는 git 제외) |

### 주행 로그(CSV) 기록 및 그래프
```bash
python3 drive_controller.py --csv
python3 plot_log.py logs/drive_20261209_140000.csv
python3 plot_log.py logs/drive_20261209_140000.csv --t0 5 --t1 15 --show
python3 compare_profile.py logs/drive_20261209_173445.csv
python3 series_summary.py "8V 전=logs/a.csv" "9V 전=logs/b.csv"
python3 disturbance_analysis.py "수정 전=logs/a.csv" "수정 후=logs/b.csv" -o logs/disturb.png
python3 release_overlay.py logs/before.csv logs/after.csv -o logs/release.png   # --profile cruise 로그 2개
```

- **부하 외란 시험 (`disturbance_analysis.py`)**: 바퀴를 띄우고 `--csv`로 기록하면서 악셀을 일정하게(±5%p) 유지 → 속도 안정 후 바퀴에 마찰을 몇 초 걸었다 제거 → 다시 안정될 때까지 대기를 반복합니다. 같은 방법으로 개루프·폐루프 모두 측정합니다(모드는 CSV `speed_mode` 열로 구분). 기준 RPM은 폐루프 = 목표 RPM, 개루프 = 부하 직전 1 s 중앙값이며, RPM이 기준보다 15% 이상 떨어지면 부하 시작, RPM이 ±10% 안 **그리고** PWM이 부하 전 값 ±6%p 안으로 1 s 유지되면 정착으로 봅니다(부하 중 속도를 회복한 PI를 정착으로 오인하지 않도록). 악셀 유지와 마찰 타이밍은 `--profile cruise`로 자동화할 수 있으며, 재현성을 위해 매번 같은 깊이(예: RPM 약 100까지)로 누르는 것을 권장합니다.

- **안전 중단 조건 (`--profile step` / `cruise` / `demo`)**: `SPACE`(Jetson E-Stop), 실제 브레이크 페달(≥ 10%), 휠 분리, ECU `RUN` 이탈, 또는 텔레메트리 0.5 s 이상 끊김 시 즉시 중단하고 운전자에게 제어를 돌려준 뒤 안전 정지합니다.
- **CSV 열**: `t_s`, `ecu`, `motor_en`, `motor_fresh`, `hw_estop`, `jetson_estop`, `speed_mode`, `stall_fault`, `steer`, `accel`, `brake`, `pwm_pct`, `target_rpm`, `rpm`, `kmh`, `profile`

### PySide6 / QML 계기판 (`gauge_app.py`)

```bash
# 최초 1회 설치 (계기판에만 필요)
python3 -m pip install --user PySide6

# 실행 (drive_controller.py와 별도 터미널에서 실행, 순서 무관)
cd Jetson_Controller
python3 gauge_app.py                  # 창 모드
python3 gauge_app.py --fullscreen     # 전체화면 (커서 숨김)
python3 gauge_app.py --units rpm      # 큰 눈금을 RPM으로 표시
```
- **단축키**: `Esc` / `Q` 종료 · `F` 전체화면 전환
- **SSH 접속 시 Jetson 모니터에 띄우기**:
  ```bash
  DISPLAY=:0 python3 gauge_app.py --fullscreen
  # GDM 자동 로그인 환경에서 :1이거나 권한 오류 시:
  DISPLAY=:1 XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority python3 gauge_app.py --fullscreen
  ```
- **화면 구성 (`qml/Main.qml`)**: 중앙 원형 속도계(`km/h`·`RPM`, 후진 시 주황 `R`, 폐루프 시 `tgt` 목표 RPM), 좌측 브레이크/악셀 바, 우측 조향 핸들·각도·`MOTOR PWM`, 상단 ECU 상태 배지(`RUN`/`E-STOP`/`WAIT_RESTART`/`FAULT`/`OFF`)·`MOTOR EN`·`HW E-STOP`·`JETSON E-STOP`·주행 모드/고장 램프(`OPEN LOOP` / `PI SPEED` / 빨간 `STALL`), 하단 `MOTOR LINK LOST (no CAN 0x200)` 경고 및 500 ms 무수신 시 `NO SIGNAL` 오버레이.

### 하드웨어 없이 계기판 시험
```bash
python3 fake_telemetry.py                     # drive: 가속→순항→감속→제동→후진, 조향 사인파
python3 fake_telemetry.py --scenario estop    # OFF/RUN/E-STOP/WAIT_RESTART/FAULT/MOTOR LINK LOST 순환
python3 fake_telemetry.py --scenario dropout  # 2초 송신 / 1초 끊김 반복 → NO SIGNAL 확인
```

### 계기판 설정 (`controller_config.json` → `dashboard`)

| 키 | 기본값 | 설명 |
|---|---|---|
| `udp_host` / `udp_port` | `127.0.0.1` / `47800` | 텔레메트리 UDP 주소 (송신·수신 공통) |
| `wheel_diameter_mm` | `65.0` | 바퀴 지름 (km/h 환산에 사용) |
| `final_drive_ratio` | `1.0` | 엔코더 출력축 → 바퀴 사이 추가 감속비 (모터 내장 9.6:1은 펌웨어 반영) |
| `max_rpm` / `max_kmh` | `400` / `5.0` | 속도계 눈금 최대값 |
| `stale_timeout_ms` | `500` | 이 시간 이상 수신이 없으면 `NO SIGNAL` |

`km/h = RPM / final_drive_ratio × π × wheel_diameter_mm / 1,000,000 × 60`

### 단위 테스트 실행
```bash
cd Jetson_Controller
python3 -m unittest test_controller.py -v
```
