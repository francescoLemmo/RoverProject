# Guida Operativa del Team — Mini Rover

Questo documento è la **mappa condivisa** per tutti e 3 i membri del team. L'obiettivo è lavorare in modo incrementale (**far funzionare il rover un pezzo alla volta**) usando **un unico repository**, così da coprire contemporaneamente **RTSA**, **EDC** e **AES** senza rifare il lavoro due volte.

---

## 1. Come lavoriamo insieme (Regole d'oro)

1. **Cartella di lavoro:** tenere il progetto in un percorso corto **senza spazi né accenti** (es. `C:\RoverProject`) per evitare errori di STM32CubeIDE / GCC su Windows.
2. **`reference_st/` è in SOLA LETTURA:** contiene il firmware ufficiale ST (`STSW-ROBKIT1-V2.1.0`, escluso da Git). Non modificarlo e non fare *Generate Code* lì dentro: tutte le nostre modifiche vanno in `firmware/`.
3. **Documento tecnico unico di riferimento:** tutte le scelte (periodi, frame CAN/UART, soglie, Task Set, FDIR) vivono in [`ICD_MiniRover_V5.md`](./ICD_MiniRover_V5.md) e [`minirover.dbc`](./minirover.dbc). Prima di cambiare un ID CAN, un periodo o una soglia, si aggiorna l'ICD/DBC e si avvisa il team.
4. **Doxygen + GPLv2 dal giorno 1:** ogni nuovo file `.c`/`.h` parte copiando l'intestazione in [`template_header.h`](./template_header.h) (indicare sempre se il file è scritto a mano o auto-generato da CubeMX / Embedded Coder / `cantools`). Non modificare le intestazioni dei file vendor ST (`Drivers/`, `Middlewares/`).
5. **Un solo codice per RTSA e AES (`#ifdef RTSA_STUB_MODE`):** dentro i task FreeRTOS chiamiamo le funzioni reali di controllo/Stateflow, racchiuse in `#ifdef RTSA_STUB_MODE` per poter compilare istantaneamente la versione a stub temporizzati richiesta da RTSA. I 3 pacchetti separati si generano con `python tools/export_deliverables.py`.

---

## 2. Divisione dei Ruoli (Team da 3)

Dividere **`H7`** e **`G4`** su due membri distinti — ognuno autore del proprio modello MATLAB/Stateflow indipendente (`H7_Supervisor` vs `G4_Supervisor`, generati con Embedded Coder) su hardware e sensori diversi — realizza in modo naturale e dimostrabile la **diversità di progetto di livello 2** richiesta da `REQ-OBB-15` (vedi `ICD_MiniRover_V5.md` §6.1).

| Membro | Schede / Hardware | Focus Principale | Deliverable che guida |
| :--- | :--- | :--- | :--- |
| **Persona A** | `STM32G071` (`STEVAL-ROBKIT1-2`: motori, encoder, IMU `LSM6DSR`) | Identificazione $G(s)$, PID `10 ms`, uniciclo, odometria Midpoint, rampa smooth, Pitch/Roll, `USART2` (`uart_bridge.c`) | **Relazione EDC** + firmware `G0` |
| **Persona B** | `NUCLEO-G474RE` + `ESP32-S3-N16R8` + 2× `WCMCU-2551` (`MCP2551`) + 3× `HC-SR04` + Gamepad **8BitDo BLE** | `FDCAN1`, 3× `HC-SR04` TDM, temp interna `G4`, gateway `ESP32-S3` dual-core + Host BLE HID (`0x40B`), **`G4_Supervisor` in Stateflow** (indipendente da `H7`) | Cablaggio/Fritzing + Manuali + parte rete/FDIR **AES** |
| **Persona C** | `STM32H725` (`STEVAL-ROBKIT1-1`) + `HW-184` (`MCP2515` + `TJA1050`) | Protocollo `common/`, `SPI5 + MCP2515`, FreeRTOS `H7`, ToF `VL53L8CX`, Mag `LIS2MDL` + `LSM6DSV16BX` (`MotionEC`), `VBAT`, logging, **`H7_Supervisor` in Stateflow** | **Relazione RTSA** + UML/Stateflow `H7` **AES** |

*(Vedi [`DIVISIONE_LAVORO.md`](./DIVISIONE_LAVORO.md) per cartelle Git e task operativi di dettaglio.)*

---

## 3. Scaletta Progressiva (8 Mini-Milestone)

Ogni milestone produce qualcosa di verificabile sul rover e riempie una sezione delle 3 relazioni ufficiali in `docs/official/`:

- [x] **M0 — Protocollo V5.0, DBC & Infrastruttura:** `ICD_MiniRover_V5.md`, `minirover.dbc`, `firmware/common/` (`rover_protocol.h`, `minirover.c/.h`, `rover_crc8.c/.h`, `uart_bridge.c/.h`), `tests/unit_protocol/`, `Doxyfile` e `tools/export_deliverables.py`. *(→ Relazione AES §3)*
- [ ] **M1 — Ruote & Encoder vivi (`G0`):** verifica encoder a mano (~1060 tick/giro) + acquisizione CSV gradino open-loop. *(→ Relazione EDC §2)*
- [ ] **M2 — Motori controllati (`G0`):** PID discreto `10 ms` con anti-windup + uniciclo + rampa smooth dentro FreeRTOS su `G0`. *(→ Relazione EDC §3–5, RTSA §2)*
- [ ] **M3 — IMU & Odometria (`G0`):** lettura `LSM6DSR` (`I2C2`), Pitch/Roll (`±20°`) e odometria Midpoint (`0x30C`/`0x314`/`0x31C`). *(→ Relazione EDC §4, §7)*
- [ ] **M4 — Bus vivo (`H7`/`G4 ↔ CAN ↔ ESP32-S3 ↔ UART ↔ G0`):**
  - [x] CAN `250 kbps / SP 75%` + `T_G4_Temp_Health` (`0x50A`) + `T_G4_Sonar_TDM` (`0x412`) su `G4` e gateway `ESP32-S3` (`0x513`) verificati a banco.
  - [ ] Bring-up `STM32H725` sul bus CAN (`SPI5 + HW-184/MCP2515`) e collegamento UART2 verso `G0`. *(→ Relazione AES §3)*
- [ ] **M5 — Guida manuale (`ESP32-S3` BLE):** Host BLE HID per gamepad **8BitDo** su Core 0 (`0x40B CAN_ESP32_JOYSTICK` + `BTN1` E-Stop / `BTN2` Rearm). *(→ Relazione AES §1, RTSA §2)*
- [ ] **M6 — Percezione completa (`H7` + `G4`):** `ToF 8×8` (3 zone + cliff `25 cm`, `0x419`), `LIS2MDL + LSM6DSV16BX + MotionEC` (`0x311`) e `VBAT` (`0x519`) su `H7` integrati con i 3× `HC-SR04` TDM già attivi su `G4`. *(→ Relazione EDC §6, AES §2)*
- [ ] **M7 — Ridondanza & FDIR (`H7_Supervisor` + `G4_Supervisor` in Stateflow):** consenso `H7–G4` (`0x109/0x10A`), isolamento guasti (9 casi FDIR, *fail-operational* simmetrico), Modalità Degradata (`50%` / `30%`), logging. *(→ Relazione AES §4–5)*
- [ ] **M8 — Estrazione & Consegna:** Trace FreeRTOS con `RTSA_STUB_MODE`, Unit/Integration Test, Fritzing, Doxygen/GPLv2, 3 manuali, export `minirover-rtsa`/`edc`/`aes` e video finale. *(→ Chiusura 3 Relazioni)*

---

## 4. Promemoria Hardware Salvavita (Leggere PRIMA di cablare!)

* **Moduli CAN (`250 kbps`, Classic CAN 2.0A, Sample Point `75%`, massa `GND` comune):**
  * `NUCLEO-G474RE` (`FDCAN1` su **`PA11` RX / `PA12` TX**, *verificato a banco*) → **`WCMCU-2551`** (`MCP2551` alimentato a 5 V dalla Nucleo).
  * `ESP32-S3-N16R8` (`TWAI` su **`GPIO4` TX / `GPIO5` RX**, `UART2` su **`GPIO17` TX / `GPIO16` RX**, *verificato a banco*) → **`WCMCU-2551`**. **OBBLIGATORIO partitore `1 kΩ + 2 kΩ`** su `MCP2551 RXD → GPIO5` perché l'`ESP32-S3` NON è 5V-tolerant! L'`ESP32-S3` supporta **solo BLE 5.0** (no Bluetooth Classic).
  * `STM32H725` (`SPI5` su `GPIO40`: `PJ10` MOSI Pin 19, `PJ11` MISO Pin 21, `PK0` SCK Pin 23, `PD10` CS Pin 24; `INT` su **`PB1`** Pin 15 / `EXTI1`; `VCC` 5 V Pin 2/4, `GND` Pin 20/25) → **`HW-184`** (`MCP2515` + `TJA1050`, quarzo **8.000 MHz** → `CNF1=0x00, CNF2=0xAC, CNF3=0x03`). Riconfigurare `SPI5` a **8-bit**, prescaler `/32` (~4.3 MHz), `NSSPMode = DISABLE`; mettere level shifter/partitore `1 kΩ + 2 kΩ` su `MISO` (`PJ11`) e `INT` (`PB1`).
  * **Isolamento `J1` (`H7 ↔ G0`):** su `H7` disabilitare `UART4` (`PA0/PA1` High-Z) e mettere **`PE15_MTR_BRD_GPIO_RST`** in Input/High-Z; su `G0` rimuovere ogni `printf`/`TRACE_I` da `USART2`.
  * **Terminazione CAN:** misurare **60 Ω** tra `CANH` e `CANL` a schede spente.
* **3× Sonar `HC-SR04` su `G4`:** alimentazione **5 V**, `ECHO` su pin `FT` (`PA8/PA9/PA10`, `TIM1` Input Capture, `GPIO_NOPULL`), campionati in **TDM** uno alla volta ogni **30 ms** (`L → F → R`).
* **Dati reali verificati nel firmware ST di `STM32G071` (`Robkit_MotorCtrl`):**
  * Encoder: **`1060` tick/giro** · Raggio ruota: **`3.25 cm`** · Carreggiata: **`11.5 cm`** · `PWM_MAX = 49959`.
  * Motore DX: `TIM1_CH1` (PWM), `PB10` (Dir, `SET`=avanti), `TIM2` (Enc).
  * Motore SX: `TIM16_CH1` (PWM), `PB11` (Dir, `RESET`=avanti), `TIM3` (Enc).
  * Fault hardware STSPIN: **`PA15`** (condiviso) · `STBY_RESET`: **`PD2`** · Sampling timer: **`TIM17`** (`100 Hz` = `10 ms`).

---

## 5. Dove si scrivono i documenti ufficiali

Le basi delle 3 relazioni sono allineate a **ICD v5.0** e vanno completate man mano che si chiudono le milestone:
* [`docs/official/Relazione_RTSA.md`](./official/Relazione_RTSA.md)
* [`docs/official/Relazione_EDC.md`](./official/Relazione_EDC.md)
* [`docs/official/Relazione_AES.md`](./official/Relazione_AES.md)
