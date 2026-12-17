# Relazione di Progetto — Real-Time Systems and Applications (RTSA)
**Progetto:** Mini Rover ad Alta Affidabilità (`STEVAL-ROBKIT1` + `NUCLEO-G474RE` + `ESP32-S3-N16R8`)  
**Autori:** Team ConFiG *(inserire nomi e matricole)*  
**Versione:** 0.2 (Allineata a `docs/ICD_MiniRover_V5.md` e `docs/minirover.dbc` v5.0)

---

## 1. Introduzione e Architettura del Sistema Real-Time

*Obiettivo:* progettazione, analisi teorica di schedulabilità e validazione empirica dell'architettura temporale basata su **FreeRTOS** sulle MCU del sistema distribuito (`STM32H725`, `STM32G474RE`, `STM32G071` e gateway dual-core `ESP32-S3-N16R8`), utilizzando **stub temporizzati** (`#define RTSA_STUB_MODE`) al posto della logica applicativa finale.

* **MCU 1 — `STM32H725IGT6` (`STEVAL-ROBKIT1-1`):** Supervisore primario (`H7_Supervisor` Stateflow), `SPI5 + HW-184` (`MCP2515` @ 8 MHz), MEMS `LSM6DSV16BX` + `LIS2MDL` (`MotionEC` @ 50 Hz), ToF `VL53L8CX` (`SPI3`), `VBAT` (`ADC3`), logging (`REQ-OPZ-01`).
* **MCU 2 — `STM32G474RE` (`NUCLEO-G474RE`):** Supervisore secondario in diversità (`G4_Supervisor` Stateflow indipendente), `FDCAN1` (`PA11/PA12`), 3× Sonar `HC-SR04` (TDM `TIM1`), sensore temperatura interno (`ADC1`). *(Nessun joystick cablato su `G4` in V5.0.)*
* **MCU 3 — `STM32G071CBT6` (`STEVAL-ROBKIT1-2`):** Controllo motori di basso livello (`Ts = 10 ms`), 2× encoder (`TIM2`/`TIM3`), IMU `LSM6DSR` (`I2C2`), comunicazione binaria `USART2` (`uart_bridge.c`) verso `ESP32-S3`, fail-safe autonomo (`120 ms`).
* **Gateway — `ESP32-S3-N16R8` (Dual-Core FreeRTOS):** ponte hard real-time `CAN (TWAI) ↔ UART2` su **Core 1** + Host BLE HID 8BitDo (`0x40B`) e diagnostica (`0x513`) su **Core 0**.
* **Configurazione Kernel FreeRTOS (STM32):**
  * Tick rate: `configTICK_RATE_HZ = 1000` (risoluzione `1 ms`).
  * Politica di schedulazione: **Priority-based Preemptive** (`configUSE_PREEMPTION = 1`), priorità assegnate per **Deadline Monotonic** con priorità massima riservata agli eventi sporadici di sicurezza (*Emergency Stop*).
  * Rilascio periodico deterministico: `vTaskDelayUntil` / `osDelayUntil` (zero drift).
  * Timebase HAL: timer hardware dedicato (es. `TIM6`/`TIM7`), riservando `SysTick` al kernel FreeRTOS.
  * Gestione RAM su `STM32G071` (36 KB SRAM): `[TODO — M2: documentare configTOTAL_HEAP_SIZE e stack di ogni task]`.

---

## 2. Definizione del Task Set (Allineato a `ICD_MiniRover_V5.md` §8)

### 2.1 Nodo `STM32G071` (Attuazione — 5 Task)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_G0_Emergency` | Sporadico | — *(evento)* | 5 ms | **5** (Max) | `0x009`/`0x00A`/`0x00B`, watchdog UART `> 120 ms`, `Pitch > +20°`, `PA15_EN_FAULT`, stallo: `PWM = 0` e disabilita `STSPIN240` |
| `T_G0_MotorPID` | Periodico | **10 ms** | 10 ms | **4** | Encoder `TIM2`/`TIM3` → Uniciclo → 2× PID (`Ts = 10 ms`) Anti-Windup → Rampa Smooth → Odometria Midpoint → PWM; ogni 2 cicli notifica `EV_ENC_RDY` |
| `T_G0_UART_Rx` | Sporadico | *(~20 ms)* | 10 ms | **3** | Risvegliato da DMA/Idle `USART2`: FSM `uart_bridge.c`, verifica `CRC8_U` e `crc8` interno, aggiorna setpoint (Mutex), riarma watchdog `120 ms` |
| `T_G0_IMU` | Periodico | **20 ms** | 20 ms | **2** | `LSM6DSR` (`I2C2`) a 50 Hz → `Pitch`, `Roll`, `yaw_rate`, check locale `±20°` e coerenza encoder/gyro → notifica `EV_IMU_RDY` |
| `T_G0_UART_Tx` | Sincr. *(event-driven)* | *(20 ms)* | 20 ms | **1** (Min) | **Precedenza (senza timer proprio):** attende `EV_ENC_RDY & EV_IMU_RDY` (con timeout) → invia `0x30C` + `0x314` (cicli pari) o `0x31C` (dispari) |

### 2.2 Nodo `STM32H725` (Supervisore Primario — 7 Task)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_H7_Emergency` | Sporadico | — *(evento)* | 10 ms | **7** (Max) | `btn_estop` da `0x40B`, ricezione `0x00A`, batteria critica → invia `0x009` (ripetuto `20 ms`), forza `v_ref = 0` su `0x209`, notifica *safe-suspend* a `T_H7_SDLog` |
| `T_H7_CAN_Rx` | Sporadico | *(ISR `EXTI`)* | 10 ms | **6** | Legge `MCP2515` su `SPI5` (Mutex SPI5), valida `crc8` (ID 16-bit + payload) e `seq_cnt`, aggiorna Stato Globale e `last_rx_tick` |
| `T_H7_MEMS` | Periodico | **20 ms** | 15 ms | **5** | `LSM6DSV16BX` + `LIS2MDL` a 50 Hz → `MotionEC` → heading e `pitch/roll/yaw_rate` → ogni 2 cicli (25 Hz) invia `0x311` (`CAN_H7_IMU`) → **sblocca** `T_H7_Supervisor` |
| `T_H7_Supervisor` | Sincr. *(event-driven)* | *(20 ms)* | 20 ms | **4** | **Precedenza (senza timer proprio):** sbloccato da `T_H7_MEMS`. Timeout `60 ms`, automa **`H7_Supervisor` Stateflow** (consenso, FDIR, Heading PID, evitamento) → `0x109`, `0x209` |
| `T_H7_ToF_Percep` | Periodico | **50 ms** | 50 ms | **3** | Polling non bloccante `vl53l8cx_check_data_ready` (~15 Hz) → 3 zone (righe `0..3`) + Cliff `25 cm` (righe `4..7`) → invia `0x419` con l'ultimo heading |
| `T_H7_Health` | Periodico | **100 ms** | 100 ms | **2** | Timer d'isteresi termico/batteria; ogni 2 cicli (200 ms) legge `VBAT` (`PF5/ADC3_INP4`) e invia `0x519` |
| `T_H7_SDLog` | Periodico | **200 ms** | 200 ms | **1** (Min) | Svuota il ring-buffer di log (su bus/memoria separata dal `MCP2515`); auto-sospeso in *safe point* durante `EMERGENCY` |

### 2.3 Nodo `STM32G474RE` (Supervisore Secondario — 5 Task)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_G4_Emergency` | Sporadico | — *(evento)* | 10 ms | **5** (Max) | `btn_estop` da `0x40B`, ricezione `0x009`, termico critico (`≥ 60 °C` per `3 s`) → invia `0x00A` (ripetuto `20 ms`) e, se master, `0x20A` con `v_ref = 0`. *(Sonar `< 70 cm` NON passa di qui.)* |
| `T_G4_CAN_Rx` | Sporadico | *(ISR `FDCAN1`)* | 10 ms | **4** | Legge FIFO `FDCAN1`, valida `crc8` e `seq_cnt`, aggiorna Stato Globale (`0x40B`, `0x109`, ecc.) e `last_rx_tick`; sveglia `T_G4_Emergency` su `btn_estop = 1` |
| `T_G4_Supervisor` | Periodico | **20 ms** | 20 ms | **3** | Unico task a `20 ms` su `G4` (`osDelayUntil(20 ms)`). Timeout `60 ms`, automa **`G4_Supervisor` Stateflow** (in diversità) → `0x10A`; se `H7` è isolata emette `0x20A` |
| `T_G4_Sonar_TDM` | Periodico | **30 ms** | 30 ms | **2** | 1 ping `HC-SR04` per ciclo (`L → F → R`, ciclo `90 ms`) con Input Capture `TIM1` (`PA8/PA9/PA10`) → `0x412` *(già implementato e validato su HW)* |
| `T_G4_Temp_Health` | Periodico | **200 ms** | 200 ms | **1** (Min) | Temperatura interna `ADC1`, conteggio `3.0 s` (15 cicli) → `0x50A` *(già implementato e validato su HW)* |

### 2.4 Nodo `ESP32-S3-N16R8` (Gateway Dual-Core FreeRTOS — Latenza `< 2 ms`)

| Task | Core | Tipo | Periodo $T_i$ | Priorità | Funzione |
| :--- | :---: | :--- | :---: | :---: | :--- |
| `T_ESP_CAN2UART` | **Core 1** | Sporadico (`twai_receive`) | *(~20 ms)* | **5** | Inoltro `ESTOP` senza filtri, failover master simmetrico `60 ms`, `0x00B` dopo `120 ms` → `UART2` *(implementato)* |
| `T_ESP_UART2CAN` | **Core 1** | Sporadico (`uart_read_bytes`) | *(~20 ms)* | **5** | FSM `uart_bridge.c` su `0x30C`/`0x314`/`0x31C`, verifica `CRC8_U`, pubblica su `TWAI` senza alterare `crc8` interno *(implementato)* |
| *Stack BLE HID* | **Core 0** | Event-driven (NimBLE/Bluepad32) | — | *(sys)* | Gestione connessione e notifiche HID 8BitDo; sveglia `T_ESP_BT_Joy` su fronte `BTN1` |
| `T_ESP_BT_Joy` | **Core 0** | Periodico + evento `BTN1` | **20 ms** | **4** | Deadzone `±5%`, check freschezza BLE `< 200 ms` → TX `0x40B CAN_ESP32_JOYSTICK` |
| `T_ESP_Diag` | **Core 0** | Periodico | **200 ms** | **2** | TX `0x513 CAN_ESP32_DIAG` (con `bt_joy_connected`) + log `UART0` (`1 Hz`) *(implementato)* |

---

## 3. Stima dei WCET e Implementazione degli Stub

* **Strumentazione per la misura dei WCET:**
  * Su **`H7` (Cortex-M7)** e **`G4` (Cortex-M4F):** contatore cicli hardware **`DWT->CYCCNT`** + toggle pin GPIO per validazione su oscilloscopio / logic analyzer.
  * Su **`G0` (Cortex-M0+, privo di `DWT->CYCCNT` e di FPU):** timer hardware free-running a risoluzione **`1 µs`** + toggle pin GPIO (minimizzando operazioni `float` e trigonometria nel ciclo a `10 ms`).

`[TODO — M2 / M6 / M8: completare le misure reali sul target; su G4 gli stub WCET_STUB_TEMP_US = 500 µs e WCET_STUB_SONAR_US = 300 µs sono già predisposti in app_freertos.c]`

| MCU | Task | $T_i$ (ms) | $D_i$ (ms) | $WCET_i$ stimato (µs) | $WCET_i$ misurato (µs) | Budget Stub (µs) | Utilizzo $C_i / T_i$ |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `G0` | `T_G0_MotorPID` | 10 | 10 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G0` | `T_G0_IMU` | 20 | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G0` | `T_G0_UART_Tx` | 20 | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_MEMS` | 20 | 15 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_Supervisor` | 20 | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_ToF_Percep` | 50 | 50 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_Health` | 100 | 100 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_SDLog` | 200 | 200 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G4` | `T_G4_Supervisor` | 20 | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G4` | `T_G4_Sonar_TDM` | 30 | 30 | `[TODO]` | `[TODO]` | `300` *(provv.)* | `[TODO]` |
| `G4` | `T_G4_Temp_Health` | 200 | 200 | `[TODO]` | `[TODO]` | `500` *(provv.)* | `[TODO]` |

---

## 4. Vincoli di Precedenza e Meccanismi di Sincronizzazione

* **Zero doppi timer sullo stesso periodo (precedenze locali alla singola MCU):**
  * **Catena `H7` (`T_H7_MEMS → T_H7_Supervisor`):** solo `T_H7_MEMS` è temporizzato con `osDelayUntil(20 ms)`; a fine ciclo rilascia una *Task Notification* che sblocca `T_H7_Supervisor` (event-driven con timeout di sicurezza).
  * **Catena `G0` (`T_G0_MotorPID` + `T_G0_IMU → T_G0_UART_Tx`):** `T_G0_UART_Tx` non ha timer proprio; attende `EV_ENC_RDY & EV_IMU_RDY` tramite *Event Group* (con timeout) prima di trasmettere `0x30C` + `0x314`/`0x31C`.
  * **Nodo `G4`:** avendo spostato il joystick BLE su `ESP32-S3`, `T_G4_Supervisor` è l'unico task a `20 ms` ed è un periodico autonomo (`osDelayUntil(20 ms)`).
  * **Sequenziamento 3× Sonar (`G4`):** macchina a stati TDM (`Left → Front → Right`, `30 ms`/ping, ciclo `90 ms`) in `T_G4_Sonar_TDM` sincronizzata con l'ISR di Input Capture `TIM1`.
* **Dati inter-MCU:** nessuna attesa bloccante su frame CAN/UART remoti; lo Stato Globale locale è protetto da **Mutex con Priority Inheritance** (`xSemaphoreCreateMutex`) e verificato tramite timestamp `last_rx_tick` (`3 × T_frame`). Su `H7`, l'accesso condiviso al bus `SPI5` (`MCP2515`) è protetto da Mutex dedicato (`spi5Mutex`).

`[TODO — M8: inserire diagramma delle precedenze e diagramma temporale Gantt]`

---

## 5. Gestione dei Modi Operativi e Preemption

### 5.1 Stato Normale → Stato Degradato (`SYS_MODE_DEGRADED`)
* **Trigger:** timeout heartbeat partner **`> 60 ms`** (3 cicli da 20 ms), 10 cicli consecutivi di disaccordo nel consenso (`200 ms`, solo `H7 → G4`), warning termico (`T_G4 ≥ 50 °C`), batteria bassa (`V_bat < 6.6 V` per `2.0 s`), guasto IMU singola o percezione parziale.
* **Azioni sui task:** la board superstite isola logicamente il partner, impone `v_max_deg = 50%` (o `30%` con `≥ 2` guasti non critici compatibili, `REQ-OPZ-05`) e disabilita le manovre di evitamento dinamico (arresto completo su qualsiasi ostacolo).

### 5.2 Stato di Emergenza (`SYS_MODE_EMERGENCY`) vs. Sicurezza Attiva (Categoria A)
* **Separazione netta (ICD v5.0 §7):** ostacoli sonar `< 70 cm` (`REQ-OBB-11`), `< 75 cm` (`REQ-OBB-14`), ToF `< 15 cm`, Cliff `> 25 cm` e `Pitch ±20°` sono gestiti come **Categoria A (Sicurezza Attiva Reversibile)** tramite `maneuver_cmd` dal supervisore (e frenata locale su `G0` per `Pitch > +20°`) — **NON** emettono frame `ESTOP` né entrano nel latch di emergenza.
* **Trigger `EMERGENCY` (Categoria B):** `btn_estop` (`BTN1` in `0x40B`), ricezione `0x009`/`0x00A`, guasti critici (attuatori, odometria, stallo, doppia IMU `G0+H7`, termico critico `≥ 60 °C` per `3.0 s`, batteria `< 6.0 V`, perdita totale comunicazione `> 120 ms` / `0x00B`).
* **Preemption & Safe-Point Descheduling:** il task `T_*_Emergency` (priorità massima) prelaziona immediatamente i task ordinari, invia `0x009`/`0x00A` (immediato `< 10 ms` e ripetuto ogni `20 ms`) / taglia il PWM su `G0`. **È vietato `vTaskSuspend()` asincrono** su task che detengono Mutex/SPI/storage: i task non critici (es. `T_H7_SDLog`) leggono un **Event Group di modalità** fuori dalle sezioni critiche e si auto-sospendono in un *safe point* dopo il flush dell'evento di fault.
* **Protocollo di Ripristino (*Rearm*, ICD v5.0 §6.4):** per cause con `hard_lock = 0`, l'uscita da `EMERGENCY` richiede (1) rover fermo (`|v_meas| < 10 mm/s`), (2) causa rimossa e nessun `hard_lock = 1`, (3) controller 8BitDo connesso (`joy_valid = 1`) e stick centrato, (4) fronte di salita di **`BTN2`** (`Start`). I guasti `hard_lock = 1` richiedono power-cycle.

---

## 6. Analisi Formale di Schedulabilità

Poiché i task set includono task sporadici e deadline $D_i < T_i$ (es. `T_H7_MEMS` con $D = 15\text{ ms} < T = 20\text{ ms}$, `T_G0_UART_Rx` e `T_*_CAN_Rx` con $D = 10\text{ ms}$), il test Utilization Bound è usato solo come controllo preliminare; la verifica formale è condotta con la **Response Time Analysis (RTA)** includendo il blocking time $B_i$ sui Mutex a Priority Inheritance:

* **Test Utilization Bound (controllo preliminare):**
  $$U = \sum_{i=1}^{n} \frac{C_i}{T_i} \le n \left(2^{1/n} - 1\right)$$
* **Response Time Analysis (RTA):**
  $$R_i^{(k+1)} = C_i + B_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(k)}}{T_j} \right\rceil C_j \le D_i$$

`[TODO — M8: inserire tabelle numeriche finali per G0, G4 e H7 generate dallo script di verifica]`

---

## 7. Validazione Empirica sul Target Reale

`[TODO — M8: inserire screenshot e analisi dei tracciati FreeRTOS Trace / SystemView / Logic Analyzer su G0, G4 e H7 (con RTSA_STUB_MODE attivo), dimostrando assenza di deadline miss in Stato Normale, Degradato ed Emergency Stop]`
