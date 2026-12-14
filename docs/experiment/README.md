# 개루프 vs 폐루프(PI) 비교 실험

> [`CAN_RTOS_Project`](../../README.md)의 구동 모터 기동 편차 트러블슈팅을 위해 **공급 전압(8 V / 9 V)**과 **기어박스 윤활(그리스 전 / 후)** 조건을 바꿔가며 **개루프(Duty 고정)**와 **폐루프 PI(목표 RPM 고정)**를 비교 측정한 원본 데이터와 그래프입니다.

## 1. 실험 배경 및 조건

- **문제 상황**: 개루프 주행에서 정지 마찰 편차로 인해 모터 상태가 좋으면 PWM 40%부터 구동되지만, 마찰이 크면 PWM 66~67%까지 안 돌다가 70% 부근에서 급출발하는 현상이 발생했습니다.
- **측정 방법**: 바퀴를 띄운 상태에서 `Jetson_Controller/drive_controller.py --profile step --profile-repeat 1` 실행 (4회 본 실험 모두 동일 펌웨어 기준, 한 번에 한 가지 조건만 변경)
- **시험 순서**: 각 모드(`OPEN` → `PI`)마다 악셀 **30% / 60% / 100%**를 6초씩 인가(목표 RPM: **192 / 270 / 376 RPM**), 단계 사이에 브레이크 30% 1.5초 + 정지 휴식 2.5초
- **정상 상태 산출 기준**: 각 단계 마지막 2초 구간의 평균값

| 측정 | 조건 | 원본 로그 (`data/`) |
|---|---|---|
| 1 | 8 V, 그리스 전 | [`drive_20261209_173445.csv`](data/drive_20261209_173445.csv) |
| 2 | 9 V, 그리스 전 | [`drive_20261209_173816.csv`](data/drive_20261209_173816.csv) |
| 3 | 8 V, 그리스 후 | [`drive_20261209_174425.csv`](data/drive_20261209_174425.csv) |
| 4 | 9 V, 그리스 후 | [`drive_20261209_174645.csv`](data/drive_20261209_174645.csv) |
| 참고 | 첫 개루프 수동 주행 (67% 미기동 → 70% 급출발) | [`drive_20261209_133518.csv`](data/drive_20261209_133518.csv) |
| 참고 | 개선 전 PI (목표 불일치, 출발 적분 누적으로 오버슈트 최대 95%) | [`drive_20261209_165137.csv`](data/drive_20261209_165137.csv) |

---

## 2. 핵심 결과 요약

<p align="center">
  <img src="figures/07_series_summary.png" alt="4가지 조건의 정상 상태 RPM 및 PWM 요약" width="96%" />
</p>

### 개루프 vs 폐루프(PI) 종합 비교

| 비교 항목 | 개루프 (Duty 고정) | 폐루프 PI (속도 고정) |
|---|---|---|
| **출발 신뢰성** | 악셀 30%·그리스 후 조건에서 4회 중 2회 출발 실패 | 모든 조건에서 **0.10 ~ 0.20 s** 내 출발 |
| **외란(전압·마찰) 대응** | 페달 30%에서 조건에 따라 **출발 실패 ~ 306 RPM** 변동 | 듀티를 **40 ~ 48%**로 자동 조절해 목표 RPM 유지(**191~192** / 270 / 376) |
| **그리스 윤활 영향 (9 V)** | 출발 저항 증가(30% 실패, 60% 출발 2.2 s 지연), 주행 중 +6~10% 빨라짐 | 속도와 출발 시간은 유지, 필요 듀티만 **2~3%p 감소** |
| **최고 속도** | 더 빠름 (악셀 100% 최대 **536 RPM**) | 목표 RPM 수준으로 제어·제한 (**383 ~ 395 RPM**) |
| **저속 안정성** | 듀티 고정으로 속도 변화가 비교적 일정 | 엔코더 분해능 한계(~1.4 RPM)와 PI 보정이 겹쳐 미세 흔들림 존재 |

### 한계
- 조건별 1회 측정이며 측정 순서가 고정되어 모터 온도 변화 영향이 일부 섞일 수 있습니다.
- 바퀴를 띄운 무부하 벤치 조건에서 측정했습니다.

---

## 3. 그래프 목록 (`figures/`)

| 파일 | 내용 |
|---|---|
| [`01_openloop_first_drive.png`](figures/01_openloop_first_drive.png) | 첫 개루프 주행: 듀티 67%까지 정지해 있다가 70% 부근에서 급출발 |
| [`02_pi_before_fix_8V.png`](figures/02_pi_before_fix_8V.png) | 개선 전 PI: 목표 불일치 및 정지 중 적분 누적으로 큰 오버슈트 발생 |
| [`03_open_vs_pi_8V_before_grease.png`](figures/03_open_vs_pi_8V_before_grease.png) | 측정 1 (8 V, 그리스 전) 개루프 vs PI 시간 응답 |
| [`04_open_vs_pi_9V_before_grease.png`](figures/04_open_vs_pi_9V_before_grease.png) | 측정 2 (9 V, 그리스 전) 개루프 vs PI 시간 응답 |
| [`05_open_vs_pi_8V_after_grease.png`](figures/05_open_vs_pi_8V_after_grease.png) | 측정 3 (8 V, 그리스 후) 개루프 vs PI 시간 응답 (개루프 30% 출발 실패) |
| [`06_open_vs_pi_9V_after_grease.png`](figures/06_open_vs_pi_9V_after_grease.png) | 측정 4 (9 V, 그리스 후) 개루프 vs PI 시간 응답 |
| [`07_series_summary.png`](figures/07_series_summary.png) | 4가지 조건의 정상 상태 RPM·PWM 막대 요약 |
| [`08_grease_effect_9V_open_loop.png`](figures/08_grease_effect_9V_open_loop.png) | 9 V 개루프 그리스 전/후 시간 응답 비교 |
| [`09_table_grease_9V_open_loop.png`](figures/09_table_grease_9V_open_loop.png) | 9 V 개루프 그리스 전/후 수치 비교 표 |
| [`10_table_grease_9V_PI.png`](figures/10_table_grease_9V_PI.png) | 9 V PI 그리스 전/후 수치 비교 표 |
| [`11_table_grease_8V_PI.png`](figures/11_table_grease_8V_PI.png) | 8 V PI 그리스 전/후 수치 비교 표 |
| [`12_pi_windup_fix.png`](figures/12_pi_windup_fix.png) | 부하(마찰) 해제 시 PI 적분 Wind-up 급발진: 수정 전/후 속도·PWM 비교 (5절) |

---

## 4. 그래프 재생성 방법

```bash
cd Jetson_Controller
python3 compare_profile.py ../docs/experiment/data/drive_20261209_173445.csv
python3 series_summary.py \
  "8V 전=../docs/experiment/data/drive_20261209_173445.csv" \
  "9V 전=../docs/experiment/data/drive_20261209_173816.csv" \
  "8V 후=../docs/experiment/data/drive_20261209_174425.csv" \
  "9V 후=../docs/experiment/data/drive_20261209_174645.csv"
python3 release_overlay.py \
  ../docs/experiment/data/drive_20261214_210441.csv \
  ../docs/experiment/data/drive_20261214_210802.csv \
  -o ../docs/experiment/figures/12_pi_windup_fix.png
python3 disturbance_analysis.py \
  "before=../docs/experiment/data/drive_20261214_210441.csv" \
  "after=../docs/experiment/data/drive_20261214_210802.csv"
```

---

## 5. 부하 해제 시 급발진 (PI 적분 Wind-up)

<p align="center">
  <img src="figures/12_pi_windup_fix.png" alt="PI 적분 Wind-up으로 인한 급발진 해결: 수정 전/후 속도·PWM" width="96%" />
</p>

- **문제 상황**: 폐루프(PI) 주행 중 바퀴에 마찰을 걸었다가 떼면 속도가 목표보다 크게 튀어 급발진처럼 느껴졌습니다.
- **측정 방법**: 바퀴를 띄운 상태에서 `drive_controller.py --profile cruise` (악셀 50% 고정, PI 목표 244 RPM). 화면 신호에 맞춰 바퀴를 3초 눌러 RPM을 약 100까지 떨어뜨린 뒤 놓기를 5회 반복, 수정 전/후 동일 절차
- **원인**: 마찰을 버티느라 적분값이 듀티를 51% → 상한 80%까지 끌어올렸고, 마찰이 사라진 뒤에도 적분값이 Ki 속도로만 빠져 약 1.5 s 동안 80% 근처가 유지되었습니다. 기존 anti-windup(적분 상한, 포화 중 적분 정지)은 포화 **이전**에 쌓인 값은 막지 못합니다.
- **수정**: 목표보다 5% 이상(최소 10 RPM) 빨라지면 부하가 해제된 것으로 보고 양(+)의 적분값을 20 ms마다 절반으로 감소 (`motor_actuators.c` `speed_pi_step`)
- **상세 설명**: PID 원리, 수정 전/후 핵심 코드, 원인 계산식은 [`pi_windup_fix.md`](pi_windup_fix.md) 참고

| 지표 (PI, 5회 평균) | 수정 전 | 수정 후 |
|---|---:|---:|
| 오버슈트 | 42.5 ± 1.1 % | **17.5 ± 0.8 %** |
| 목표 +10 % 초과 시간 | 2.4 s | **1.1 s** |
| 정착 시간 (정점 → 안정) | 1.9 s | **1.0 s** |
| 최대 듀티 (마찰 대응력) | 80 % | 79 % (유지) |
| 개루프 오버슈트 (대조군) | 0.0 % | 2.2 % |

| 원본 로그 (`data/`) | 내용 |
|---|---|
| [`drive_20261214_210441.csv`](data/drive_20261214_210441.csv) | 수정 전 펌웨어, `--profile cruise` (개루프 5회 + PI 5회) |
| [`drive_20261214_210802.csv`](data/drive_20261214_210802.csv) | 수정 후 펌웨어, `--profile cruise` (개루프 5회 + PI 5회) |

### 한계 및 개선 방향
- 남은 약 17 %는 피드포워드 모델 오차 때문입니다. 무부하 벤치에서 실제 모터는 모델(`rpm ≈ 6.5 × (duty − 22)`)보다 빨라(페달 50 %: 개루프 약 300 RPM vs 모델 244 RPM) 평소 적분값이 음(−)인데, 수정 로직은 적분값을 `0`까지만 비우므로 듀티가 모델 값(약 58 %)에 머무는 동안 다시 튑니다. 적분값을 부하 이전 값으로 되돌리면 더 줄일 수 있습니다.
- 마찰은 손으로 걸었으므로 부하 크기는 RPM 하강 깊이(약 100 RPM)로 맞췄습니다. 처짐(sag)은 사람이 정한 조건이라 비교 지표로 쓰지 않았습니다.
