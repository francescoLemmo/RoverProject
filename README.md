# Mini Rover ad Alta Affidabilità (RTSA / EDC / AES)

Repository unico di sviluppo incrementale (Milestone **M1 → M8**) basato su **STMicroelectronics STEVAL-ROBKIT1** (`STM32H725` + `STM32G071`), `NUCLEO-G474RE` ed `ESP32-S3-N16R8`, allineato a **[docs/ICD_MiniRover_V5.md](docs/ICD_MiniRover_V5.md)** e **[docs/minirover.dbc](docs/minirover.dbc)**.

## Struttura del Repository

```text
RoverProject/
├── docs/                   # ICD V5.0, minirover.dbc, divisione lavoro, template GPLv2/Doxygen, relazioni
├── reference_st/           # (Locale, ignorata da git) Firmware ufficiale STSW-ROBKIT1 in sola lettura
├── firmware/
│   ├── common/             # Protocollo condiviso V5.0: rover_protocol.h, minirover.c/.h, rover_crc8.c/.h, uart_bridge.c/.h
│   ├── stm32h7_supervisor/ # STM32H725: SPI5+HW-184 (MCP2515), ToF VL53L8CX, Mag LIS2MDL, IMU, VBAT, Stateflow H7
│   ├── stm32g4_supervisor/ # NUCLEO-G474RE: FDCAN1 (PA11/PA12), temp ADC1, 3x HC-SR04 TDM, Stateflow G4
│   ├── stm32g0_motors/     # STM32G071: motori, encoder, IMU LSM6DSR, PID 10 ms, UART2
│   └── esp32_gateway/      # ESP32-S3-N16R8 (PlatformIO): gateway CAN TWAI (GPIO4/5) <-> UART2 (GPIO17/16) + BLE 8BitDo
├── matlab_edc/             # Log CSV, identificazione G(s), tuning PID, modelli Simulink/Stateflow
├── tests/
│   └── unit_protocol/      # Unit test host per protocollo V5.0, CRC-8 end-to-end e framing UART 14 B
├── tools/
│   └── export_deliverables.py # Generazione dei 3 pacchetti separati d'esame (RTSA / EDC / AES)
└── Doxyfile                # Configurazione Doxygen (esclude Drivers/, Middlewares/, reference_st/)
```

## Setup rapido dopo `git clone`

1. **SDK ST di riferimento (solo locale):** scarica **`STSW-ROBKIT1`** dal sito ST ed estrailo in `reference_st/` *(esclusa da Git)*.
2. **STM32G4 (`firmware/stm32g4_supervisor/`):** importa come progetto esistente in **STM32CubeIDE** usando un workspace esterno (`ws_cube/` è ignorata da Git). La cartella `firmware/common/` è collegata con percorso relativo.
3. **ESP32-S3 (`firmware/esp32_gateway/`):** apri direttamente in **CLion / VS Code con PlatformIO** (collega la USB-C sulla porta **`UART`/`COM`** della scheda).
4. **Protocollo CAN:** la sorgente di verità è `docs/minirover.dbc` (allineata a `docs/ICD_MiniRover_V5.md`). I file `firmware/common/minirover.c/.h` si rigenerano con:
   ```bash
   cantools generate_c_source --no-floating-point-numbers --database-name minirover docs/minirover.dbc
   ```
5. **Unit test protocollo (host):**
   ```bash
   make -C tests/unit_protocol test
   ```
6. **Esportazione dei 3 pacchetti d'esame (Traccia §5):**
   ```bash
   python tools/export_deliverables.py --dry-run
   python tools/export_deliverables.py --out dist_deliverables
   ```
7. **Licenze e stile:** usa `docs/template_header.h` (`GPL-2.0-or-later` + Doxygen, commenti in inglese) per ogni file scritto dal team (vedi [LICENSE](LICENSE)). Non modificare le intestazioni dei file vendor ST (`Drivers/`, `Middlewares/`).

## Stato Avanzamento (Milestone)

- [x] **ICD v5.0 & DBC** — 16 frame CAN 2.0A (`250 kbps`, SP `75%`), CRC-8 end-to-end su ID+payload, framing UART `14 B`, joystick BLE `0x40B`
- [x] **G4 CAN + FreeRTOS + Sonar TDM** — `T_G4_Temp_Health`, `T_G4_CAN_Rx`, `T_G4_Emergency`, `T_G4_Sonar_TDM` (`0x412`), validato su bus CAN fisico reale
- [x] **ESP32-S3 Gateway firmware** — `T_ESP_CAN2UART`, `T_ESP_UART2CAN`, `T_ESP_Diag` validati a banco con `G4`
- [ ] **H7 CAN + FreeRTOS (`stm32h7_supervisor`)** — `SPI5` + `HW-184` (`MCP2515` @ 8 MHz, `250 kbps`), ToF 8×8, Mag/IMU/`MotionEC`, VBAT
- [ ] **M1–M3** — Ruote, encoder, PID `10 ms`, IMU & odometria su `G0`
- [ ] **M4–M5** — Comunicazione end-to-end `H7/G4 ↔ CAN ↔ ESP32-S3 ↔ UART ↔ G0` + controller BLE 8BitDo (`0x40B`)
- [ ] **M6–M7** — Percezione completa + consenso `H7–G4` in diversità + 9 FDIR + Modalità Degradata
- [ ] **M8** — Consegne finali RTSA (`RTSA_STUB_MODE`), EDC, AES (`export_deliverables.py`) + Doxygen + video
