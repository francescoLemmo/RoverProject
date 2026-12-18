# Divisione del Lavoro — Team ConFiG
**Target consegna:** metà gennaio  
**Strategia:** 3 banchi paralleli senza conflitti hardware + integrazione progressiva (**M0 → M8**), allineata a [`ICD_MiniRover_V5.md`](./ICD_MiniRover_V5.md) e [`minirover.dbc`](./minirover.dbc).

---

## 1. I 3 Ruoli (Hardware, Cartelle, Responsabilità)

### Persona A — `[Nome]` · Motori `STM32G071` & Controllo (EDC)
* **Hardware sul banco:** Base motori `STEVAL-ROBKIT1-2` (`STM32G071`, driver `STSPIN240`, 2× encoder, IMU `LSM6DSR`).
* **Cartelle Git:** `firmware/stm32g0_motors/`, `matlab_edc/`
* **Branch Git:** `feat/g0-motors`
* **Esame che guida:** **EDC** *(+ FreeRTOS su `G0` per RTSA)*

### Persona B — `[Nome]` · Sensori `NUCLEO-G4`, Rete `ESP32-S3` / CAN & BLE 8BitDo
* **Hardware sul banco:** `NUCLEO-G474RE` + `ESP32-S3-N16R8` + 2× `WCMCU-2551` + 3× `HC-SR04` + Gamepad **8BitDo BLE**.
* **Cartelle Git:** `firmware/stm32g4_supervisor/`, `firmware/esp32_gateway/`
* **Branch Git:** `feat/g4-can-esp32`
* **Esame che guida:** **Rete/HW/Fritzing/Manuali AES** + **`G4_Supervisor` in MATLAB/Stateflow** *(modello indipendente in diversità rispetto ad `H7`)*

### Persona C — `[Nome]` · Protocollo `common/`, `STM32H7` & RTSA / Stateflow `H7`
* **Hardware sul banco:** Scheda `STEVAL-ROBKIT1-1` (`STM32H725`: ToF `VL53L8CX`, Mag `LIS2MDL`, IMU `LSM6DSV16BX`, `VBAT`) + `HW-184` (`MCP2515` + `TJA1050`).
* **Cartelle Git:** `firmware/common/`, `firmware/stm32h7_supervisor/`, `tests/unit_protocol/`, `tools/`
* **Branch Git:** `feat/h7-common`
* **Esame che guida:** **RTSA** *(analisi schedulabilità + Trace)* + **UML / `H7_Supervisor` Stateflow** *(AES)*

> **Perché questa divisione funziona:**
> 1. Nessuno aspetta l'hardware di un altro: `G0`, `G4+ESP32-S3` e `H7` procedono in parallelo.
> 2. Avere **Persona C** autrice del modello Stateflow `H7_Supervisor` e **Persona B** autrice del modello Stateflow indipendente `G4_Supervisor` (su MCU, controller CAN e IMU differenti) realizza la **diversità di progetto di livello 2** (`REQ-OBB-15`, `ICD_MiniRover_V5.md` §6.1).

---

## 2. Stato Corrente e Prossimi Obiettivi (Snapshot 17 Dicembre)

### Persona A (`G0` + EDC)
- [ ] **M1a:** Verificare entrambi gli encoder a mano in Live Expressions (`TIM2->CNT`, `TIM3->CNT` ≈ `1060` tick/giro) e far girare i 2 motori a vuoto.
- [ ] **M1b:** Registrare il CSV della risposta al gradino open-loop (`PWM` fisso, velocità **grezza** ogni `10 ms`, a vuoto e a terra) e identificare $G(s) = K/(\tau s + 1)$ in MATLAB.
- [ ] **M2:** Progettare il PID discreto (`Ts = 10 ms`, Clamping Anti-Windup) + modello uniciclo + rampa smooth (`a_smooth = 0.40 m/s²`), e portarli dentro **FreeRTOS** su `G0`.
- [ ] **M3:** Integrare `LSM6DSR` (`I2C2`), Pitch/Roll (`±20°`), odometria Midpoint e `firmware/common/uart_bridge.c` su `USART2` (`0x30C`, `0x314`, `0x31C`, watchdog `120 ms`).
- [ ] Aggiornare `docs/official/Relazione_EDC.md` (§2, §3, §5).

### Persona B (`G4` + `ESP32-S3` + Rete / BLE)
- [x] Su `NUCLEO-G474RE`: letti **sensore temperatura interno** (`ADC1`, `0x50A`) e **3× `HC-SR04` TDM** (`TIM1` Input Capture, `30 ms`/ping, `0x412`) dentro FreeRTOS (`T_G4_Temp_Health`, `T_G4_CAN_Rx`, `T_G4_Emergency`, `T_G4_Sonar_TDM`).
- [x] Acceso **CAN Bus (`250 kbps`, Classic CAN 2.0A, SP `75%`)** tra `G4` (`FDCAN1` `PA11/PA12`) ed `ESP32-S3` (`TWAI` `GPIO4/5`) con 2× `WCMCU-2551` e **60 Ω** di terminazione.
- [x] Implementato gateway `ESP32-S3` (`T_ESP_CAN2UART`, `T_ESP_UART2CAN`, `T_ESP_Diag` `0x513`, `UART2` `115200 bps` su `GPIO17/16` con `uart_bridge.c`, failover `60 ms` / `0x00B` a `120 ms`).
- [ ] **M5:** Aggiungere **Host BLE HID** su Core 0 di `ESP32-S3` per controller **8BitDo** (`T_ESP_BT_Joy` → `0x40B CAN_ESP32_JOYSTICK`, deadzone ±5%, `BTN1` immediato, `bt_joy_connected` in `0x513`) e ricezione `0x40B` su `G4`.
- [ ] **M7:** Modellare **`G4_Supervisor` in MATLAB/Stateflow** (generazione Embedded Coder) e integrarlo in `T_G4_Supervisor` (`20 ms`, `0x10A` / `0x20A`).

### Persona C (`common/` + `H7` + RTSA)
- [x] Unificato `firmware/common/` su `main` (`rover_protocol.h`, `minirover.c/.h` da `minirover.dbc` V5.0, `rover_crc8.c/.h`, `uart_bridge.c/.h`), aggiunti `tests/unit_protocol/`, `Doxyfile` e `tools/export_deliverables.py`.
- [ ] **H7 Bring-up + CAN:** progetto `firmware/stm32h7_supervisor/` completato a livello architetturale (7 task FreeRTOS con precedenza `T_H7_MEMS → T_H7_Supervisor`, Stato Globale replicato su tutti i 10 frame RX, `H7_Supervisor` Stateflow-ready C + `models_aes/h7_supervisor_init_bus.m` + `tests/unit_h7_supervisor/`, `T_H7_Health` con isteresi `1.0 s` / `0.3 s`, `RTSA_STUB_MODE` + `DWT->CYCCNT` WCET); validare a banco il loopback `MCP2515` (`PB1` Pin 15 / `EXTI1`) e poi il ping-pong CAN con `G4`/`ESP32-S3`.
- [ ] **M6 (`H7`):** integrare task FreeRTOS (`T_H7_MEMS` 20 ms `LIS2MDL + LSM6DSV16BX + MotionEC` → `0x311`; `T_H7_ToF_Percep` 50 ms `VL53L8CX` 8×8 3 zone + Cliff 25 cm → `0x419`; `T_H7_Health` 100 ms `VBAT` → `0x519`).
- [ ] **M7–M8:** modellare **`H7_Supervisor` in MATLAB/Stateflow** (Embedded Coder), script **RTA / schedulabilità** e misure WCET/Trace (`RTSA_STUB_MODE`).

---

## 3. Orizzonte fino a Metà Gennaio

| Periodo | Traguardo del Team |
| :--- | :--- |
| **17 – 22 Dic** | **H7 sul CAN + M1–M5:** `H7` (`SPI5 + MCP2515`) live sul bus CAN con `G4` ed `ESP32-S3`; 8BitDo BLE (`0x40B`) su `ESP32-S3`; motori/PID/IMU/UART2 su `G0` → **rover guidabile via CAN**. |
| **23 – 31 Dic** *(da casa)* | **M6 + Modelli & Doc:** ToF/Mag/`MotionEC` su `H7`; chiusura **Relazione EDC**, bozza avanzata **Relazione RTSA**, UML + `H7_Supervisor` Stateflow (C) e `G4_Supervisor` Stateflow (B), bozza 3 manuali. |
| **1 – 8 Gen** | **M7:** Integrazione consenso `H7–G4`, test dei **9 guasti (FDIR)**, Modalità Degradata (`50%`/`30%`), logging. |
| **9 – 15 Gen** | **M8:** Trace finali **RTSA** (`#define RTSA_STUB_MODE`), Fritzing, Doxygen + GPLv2, export 3 pacchetti (`export_deliverables.py`), chiusura 3 relazioni e video dimostrativo. |

---

## 4. Promemoria Tecnici Obbligatori (Zero danni!)

1. **5 V → 3.3 V su `ESP32-S3`:** l'`ESP32-S3` **NON è 5V-tolerant** → partitore **`1 kΩ + 2 kΩ`** tra `WCMCU-2551 RXD` e **`GPIO5`** (`TWAI_RX`).
2. **Quarzo `8.000 MHz` su `HW-184` (`H7`):** configurare `MCP2515` per **8 MHz** (`CNF1=0x00, CNF2=0xAC, CNF3=0x03`, 250 kbps, SP 75%), `SPI5` a **8-bit / ~4.3 MHz**, `INT` su **`PB1` (`GPIO40` Pin 15, `EXTI1`)**, level shifter/partitore `1 kΩ + 2 kΩ` su `MISO` (`PJ11`) e `INT` (`PB1`), e isolare `J1` (`UART4` off, `PE15` High-Z).
3. **Un solo riferimento per tutti:** [`docs/ICD_MiniRover_V5.md`](./ICD_MiniRover_V5.md) + [`docs/minirover.dbc`](./minirover.dbc). Non modificare mai file dentro `reference_st/`.
4. **Header GPLv2 + Doxygen:** usare `docs/template_header.h` all'inizio di ogni nuovo file `.c`/`.h`.
