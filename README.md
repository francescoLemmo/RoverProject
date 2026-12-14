# Mini Rover ad Alta Affidabilità (RTSA / EDC / AES)

Repository unico di sviluppo incrementale (Milestone **M1 → M8**) basato su **STMicroelectronics STEVAL-ROBKIT1** (`STM32H725` + `STM32G071`), `NUCLEO-G474RE` ed `ESP32-S3-N16R8`.

## Struttura del Repository

```text
RoverProject/
├── docs/                   # ICD (V3), minirover.dbc, divisione lavoro, template GPLv2/Doxygen, relazioni
├── reference_st/           # (Locale, ignorata da git) Firmware ufficiale STSW-ROBKIT1 in sola lettura
├── firmware/
│   ├── common/             # Protocollo condiviso: minirover.c/.h (da cantools), rover_crc8.c/.h, uart_bridge.c/.h
│   ├── stm32g0_motors/     # STM32G071: motori, encoder, IMU LSM6DSR, PID 10 ms, UART2
│   ├── stm32g4_supervisor/ # NUCLEO-G474RE: FDCAN1 (PA11/PA12), temp ADC1, 3x HC-SR04, joystick, Stateflow G4
│   ├── stm32h7_supervisor/ # STM32H725: SPI5+HW-184, ToF VL53L8CX, Mag LIS2MDL, IMU, VBAT, Stateflow H7
│   └── esp32_gateway/      # ESP32-S3-N16R8 (PlatformIO): gateway CAN TWAI (GPIO4/5) <-> UART2 (GPIO17/16)
└── matlab_edc/             # Log CSV, identificazione G(s), tuning PID, modelli Simulink/Stateflow
```

## Setup rapido dopo `git clone`

1. **SDK ST di riferimento (solo locale):** scarica **`STSW-ROBKIT1`** dal sito ST ed estrailo in `reference_st/` *(esclusa da Git)*.
2. **STM32G4 (`firmware/stm32g4_supervisor/`):** importa come progetto esistente in **STM32CubeIDE** usando un workspace esterno (`ws_cube/` è ignorata da Git). La cartella `common/` è collegata con percorso relativo.
3. **ESP32-S3 (`firmware/esp32_gateway/`):** apri direttamente in **CLion / VS Code con PlatformIO** (collega la USB-C sulla porta **`UART`/`COM`** della scheda).
4. **Protocollo CAN:** la sorgente di verità è `docs/minirover.dbc` (allineata a `docs/ICD_MiniRover_V3.md`). I file `firmware/common/minirover.c/.h` si rigenerano con `cantools generate_c_source --no-floating-point-numbers --database-name minirover docs/minirover.dbc`.
5. **Licenze e stile:** usa `docs/template_header.h` (GPL-2.0-or-later + Doxygen, commenti in inglese) per ogni file scritto dal team. Non modificare le intestazioni dei file ST (`Drivers/`, `Middlewares/`).

## Stato Avanzamento (Milestone)

- [x] **ICD v3.0 & DBC** — 16 frame CAN 2.0A (`250 kbps`, SP `75%`), CRC-8 end-to-end su ID+payload, framing UART `14 B`
- [x] **G4 CAN + FreeRTOS base** — `T_G4_Temp_Health`, `T_G4_CAN_Rx`, `T_G4_Emergency`, validato su bus CAN fisico reale (2× G4 + 2× `WCMCU-2551`)
- [x] **ESP32-S3 Gateway firmware** — `T_ESP_CAN2UART`, `T_ESP_UART2CAN`, `T_ESP_Diag` pronti per test a banco
- [ ] **M1–M3** — Ruote, encoder, PID `10 ms`, IMU & odometria su `G0`
- [ ] **M4** — Comunicazione end-to-end `G4 ↔ CAN ↔ ESP32-S3 ↔ UART ↔ G0`
- [ ] **M5** — Guida manuale con Joystick + `BTN1/BTN2` su `G4`
- [ ] **M6** — Percezione ostacoli (`3× HC-SR04` TDM su `G4`, `ToF 8×8` + `Mag` + `IMU` su `H7`)
- [ ] **M7** — Ridondanza & Guasti (Stateflow `H7` + Stateflow `G4` in diversità + 9 FDIR)
- [ ] **M8** — Consegne finali RTSA (`RTSA_STUB_MODE`), EDC, AES + video
