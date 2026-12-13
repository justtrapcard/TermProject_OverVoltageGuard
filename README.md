# TermProject_OverVoltageGuard

STM32F103RB(Nucleo-F103RB) 기반의 **과전압 자동 감지 및 20 kHz PWM 출력 차단 보호 시스템**입니다.

## 1. 시스템 스펙
- **MCU / 클럭:** STM32F103RB (Proteus: STM32F103C8), SYSCLK = 72 MHz (HSE 8 MHz × PLL 9), APB2 = 72 MHz, APB1 = 36 MHz
- **필수 주변장치 (3종)**
  - **ADC1 (`PA0`):** 1채널, `TIM3` TRGO(PSC=71, ARR=999) 기반 **1 kHz** 정주기 샘플링, 12-bit, Analog Watchdog(HTR=3723, ~3.00 V)
  - **TIM1 PWM (`PA8`):** PSC=0, ARR=3599, `BDTR.MOE=1` 기반 **20 kHz** PWM 출력 (분해능 1/3600)
  - **USART2 (`PA2`/`PA3`):** **115200 bps, 8N1**, 부팅 리셋 원인 및 상태·경고 메시지 출력
- **후보 주변장치 (3종 — 기준 2종 이상 충족)**
  - **① GPIO:** `PA5` 상태 LED, `PB0` 1 kHz 샘플링 모니터 토글(500 Hz), `PC13`(Proteus `PB12`) EXTI 수동 복구 버튼
  - **③ DMA:** `DMA1_Channel1` Circular 모드로 `ADC1->DR` 자동 전송
  - **④ IWDG:** 1.0 s 타임아웃(PR=64, RLR=624, 실보드 전용)

## 2. 동작 요약
1. **정상 모드 (입력 ≤ 3.0 V):** `TIM3`가 1 kHz로 `ADC1`을 트리거하고 `DMA1_Ch1`이 변환값을 메모리로 전송합니다. 변환 완료 시 `PB0`을 토글하고 입력 전압에 비례해 `TIM1_CH1(PA8)`의 20 kHz PWM 듀티비를 갱신합니다. `PA5` LED는 상시 점등되며 `USART2`로 200 ms마다 `[NORMAL]` 로그를 출력합니다.
2. **과전압 차단 모드 (입력 > 3.0 V):** `ADC1` Analog Watchdog 인터럽트가 즉시 발생해 `TIM1->CCR1 = 0`으로 PWM 출력을 0%로 차단·래치합니다. `USART2`로 `[WARNING]` 경고를 1회 출력하고 `PA5` LED가 100 ms 주기로 점멸합니다.
3. **수동 복구:** 입력 전압이 3.0 V 이하로 내려가도 자동 복구되지 않으며, 안전 전압(≤ 3.0 V) 상태에서 복구 버튼(`PC13` / Proteus `PB12`)을 눌렀을 때만 정상 모드로 복귀합니다. 전압이 여전히 3.0 V를 초과한 상태에서 누르면 차단을 유지합니다.
4. **페일세이프 (`IWDG`, 실보드 전용):** 메인 루프가 1.0 s 이상 멈추면 `IWDG`가 MCU를 자동 리셋하며, 부팅 시 `USART2`로 시스템 클럭과 리셋 원인(`IWDG`/`SW`/`POR`/`NRST`)을 출력합니다.

## 3. 빌드 및 실행 방법
- **실보드(Nucleo-F103RB):** `pio run -e nucleo_f103rb -t upload`
- **Proteus 시뮬레이션:** `pio run -e proteus_f103c8` 빌드 후 `OverVoltageGuard.pdsprj` 실행
  - *참고:* Proteus `STM32F103C8` 모델의 시뮬레이터 제약(LSI/IWDG 동기화 및 `PC13` 핀)으로 인해 시뮬레이션 빌드(`USE_PROTEUS_C8`)에서는 `IWDG`를 제외하고 복구 버튼을 `PB12`로 매핑합니다.

## 4. 시연 동영상
- **YouTube:** (https://youtu.be/oBuCwJG3xS8) (공개 방식: 일부 공개)

## 저장소 구성
- `Core/Src/main.c`: HAL 기반 메인 펌웨어 (USER CODE 영역 준수, RM0008 계산 근거 주석 포함)
- `OverVoltageGuard.pdsprj`: Proteus STM32F103C8 시뮬레이션 프로젝트
- `docs/`: 회로도 내보내기 파일 및 AD2 실측 파형 캡처 (`그림 5-1` ~ `5-3`)
