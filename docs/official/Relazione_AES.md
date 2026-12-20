# Relazione di Progetto — Advanced Embedded Systems (AES)
**Progetto:** Mini Rover ad Alta Affidabilità — System-of-Systems (`STEVAL-ROBKIT1` + `NUCLEO-G474RE` + `ESP32-S3-N16R8`)  
**Autori:** Team ConFiG *(inserire nomi e matricole)*  
**Versione:** 0.2 (Allineata a `docs/ICD_MiniRover_V5.md` e `docs/minirover.dbc` v5.0)

---

## 1. Architettura di Sistema e Requisiti Congelati

### 1.1 Visione System-of-Systems (4 Nodi)
* **`STM32H725IGT6` (`STEVAL-ROBKIT1-1`, `NODE_H7 = 1`):** Supervisore Primario (priorità decisionale nel consenso), interfaccia CAN su `SPI5` (`GPIO40`) + **`HW-184`** (`MCP2515` + `TJA1050`, quarzo `8.000 MHz`), sensore ToF `VL53L8CX` (`SPI3`), magnetometro `LIS2MDL` (`I2C1`), IMU ridondante `LSM6DSV16BX` (`I2C1`, `MotionEC` @ 50 Hz), misura tensione batteria `VBAT` (`PF5 / ADC3_INP4`, `×2.6`), NOR Flash `W25Q128JV` / lettore SD SPI esterno su bus separato (`REQ-OPZ-01`).
* **`STM32G474RE` (`NUCLEO-G474RE`, `NODE_G4 = 2`):** Supervisore Secondario (sviluppato in diversità), `FDCAN1` (`PA11/PA12`, Classic CAN 2.0A) + **`WCMCU-2551`** (`MCP2551`), 3× sonar `HC-SR04` (`TIM1` Input Capture in TDM `30 ms`/ping), sensore di temperatura interno (`ADC1`).
* **`ESP32-S3-N16R8` (`NODE_ESP32 = 3`, Dual-Core):** Gateway deterministico `CAN (TWAI, GPIO4/5) ↔ UART2 (GPIO17/16)` su Core 1 con **`WCMCU-2551`** (partitore obbligatorio `1 kΩ + 2 kΩ` su `RXD → GPIO5`) + **Host BLE 5.0 HID** su Core 0 per controller **8BitDo** (`0x40B`).
* **`STM32G071CBT6` (`STEVAL-ROBKIT1-2`, `NODE_G0 = 4`):** Controllo motori di basso livello (`STSPIN240` con fault hardware `PA15_EN_FAULT` condiviso, 2× encoder `TIM2`/`TIM3`, IMU `LSM6DSR` su `I2C2`), comunicante via `USART2` (`115200 bps`, `PA2/PA3`) con `ESP32-S3` e dotato di fail-safe autonomo (`120 ms`).

### 1.1.1 Partizionamento *Mixed-Criticality* e Conformità MISRA (*Freedom From Interference*)
* **Partizione Critica (100% C puro statico, MISRA C:2012-friendly):** tutte le MCU di controllo e supervisione (`STM32H7`, `STM32G4`, `STM32G0`), la libreria di protocollo condivisa (`firmware/common/`) e il ponte real-time `CAN ↔ UART2` su **Core 1** di `ESP32-S3` (`gateway_tasks.c`) sono scritti in **C puro senza allocazione dinamica a regime**, con tipi a larghezza fissa (`stdint.h`) e budget temporali deterministici.
* **Partizione Non-Critica BLE (`ESP32-S3` Core 0):** il solo driver BLE HID (`ble_joystick.cpp`, basato su `NimBLE-Arduino`, libreria *SOUP* per stack radio asincrono) è compilato nel sottoinsieme embedded **MISRA C++:2023** (`-fno-exceptions -fno-rtti`), con task, mutex e client BLE pre-allocati staticamente al boot e callback HID a zero allocazioni dinamiche. È confinato fisicamente su **Core 0** dietro un'interfaccia C pura (`ble_joystick.h`) e privo di autorità diretta sugli attuatori: ogni frame `0x40B` è sorvegliato end-to-end da freschezza BLE (`200 ms`), `CRC-8` + `seq_cnt` + timeout `60 ms` sui supervisori `H7`/`G4` e watchdog `120 ms` su `G0`.

### 1.2 Giustificazione dei Parametri `[A SCELTA]` e `[DA DEFINIRE]`
*(Riferimento completo: [`docs/ICD_MiniRover_V5.md`](../ICD_MiniRover_V5.md) §2)*
* **Controllo Remoto (`REQ-OBB-01..04`):** Controller **8BitDo BLE HID** su `ESP32-S3` (`0x40B`, ricevuto da entrambi i supervisori per garantire funzionamento *fail-operational* simmetrico sia su caduta `H7` sia su caduta `G4`). Semantica **Opzione A** (proporzionale diretta, deadzone `±5%`) + 2 tasti discreti (`BTN1` Stop di Emergenza, `BTN2` Rearm).
* **Ostacoli statici & improvvisi (`REQ-OBB-10/11/12`):** frenata *smooth* (`a_smooth = 0.40 m/s²`) sotto `150 cm` (inibizione partenza `< 150 cm`, rilascio `> 160 cm`); ostacolo improvviso `< 70 cm` → frenata d'emergenza (`a_max = 0.80 m/s²`) + rotazione `±60°` verso lato libero (`≥ 100 cm`) in `NORMAL` (manovra di sicurezza attiva Categoria A, non `ESTOP`).
* **Ostacolo in movimento (`REQ-OBB-14`, fascia `1.5–3.0 m`):** finestra temporale **`180 ms ≤ Δt ≤ 3000 ms`** con isteresi `±10 cm` (2 cicli TDM da `90 ms` filtrano ostacoli larghi statici; `3000 ms` copre pedoni lenti fino a `0.38 m/s` a `1.5 m`). Override hard: arresto immediato `< 75 cm`.
* **Modalità Degradata (`REQ-OBB-17`, `REQ-OPZ-05`):** **`v_max_deg = 50% · v_max_nom`** (riduzione del 75% della componente cinetica dello spazio d'arresto), **`30%`** in caso di `≥ 2` guasti non critici compatibili; arresto diretto su qualsiasi ostacolo (`< 100 cm`, frontale `< 150 cm`), evitamento dinamico disabilitato.
* **Soglie Termiche (`REQ-OBB-18`, Sez. 4.9) e Batteria:** `G4` interna: Warning `≥ 50 °C` (rientro `< 47 °C`) → Degradata; Critico `≥ 60 °C` continui per **`3.0 s`** → Safe Stop (calibrata su `T_idle ≈ 25–29 °C` verificata a banco). Batteria `VBAT` su `H7`: Low `< 6.6 V` per `2.0 s` (rientro `> 6.9 V`) → Degradata; Critico `< 6.0 V` → Safe Stop *(valori provvisori per pacco 6×AA NiMH)*.

---

## 2. Stato Globale e Partizionamento (Un Solo Owner per Variabile)

*(Riferimento completo: [`docs/ICD_MiniRover_V5.md`](../ICD_MiniRover_V5.md) §3.3)*
* **Partizione `NODE_H7`:** percezione ToF/heading (`0x419`), IMU ridondante `H7` (`0x311`), batteria e diagnostica `H7` (`0x519`), consenso `H7` (`0x109`), attuazione master `H7` (`0x209`), ESTOP `H7` (`0x009`).
* **Partizione `NODE_G4`:** 3× sonar TDM (`0x412`), temperatura interna e diagnostica `G4` (`0x50A`), consenso `G4` (`0x10A`), attuazione degradata `G4` (`0x20A`, solo se master), ESTOP `G4` (`0x00A`).
* **Partizione `NODE_G0` (via `ESP32-S3`):** odometria ruote e status/fault `G0` (`0x30C`), IMU `LSM6DSR` (`0x314`), posa Midpoint `x, y, θ` (`0x31C`).
* **Partizione `NODE_ESP32`:** controllo remoto 8BitDo BLE (`0x40B`) e diagnostica gateway/BLE (`0x513`).

Lo Stato Globale è replicato localmente su `H7` e `G4` con protezione Mutex a Priority Inheritance e timestamp `last_rx_tick` su ogni partizione.

---

## 3. Protocolli di Comunicazione Hard Real-Time

### 3.1 CAN Bus (Classic CAN 2.0A — `250 kbps`, Sample Point `75.0%`)
* **Architettura ID a 11 bit (`docs/minirover.dbc` v5.0 — 16 frame):**
  $$\text{CAN\_ID} = (\text{PRIORITY} \ll 8) \mid (\text{MSG\_TYPE} \ll 3) \mid \text{SRC\_NODE}$$
  Classi: `0` E-Stop (`0x009`/`0x00A`) · `1` Consenso (`0x109`/`0x10A`) · `2` Attuazione (`0x209`/`0x20A`) · `3` Telemetria G0 & IMU (`0x30C`/`0x311`/`0x314`/`0x31C`) · `4` Joystick & Percezione (`0x40B`/`0x412`/`0x419`) · `5` Diagnostica (`0x50A`/`0x513`/`0x519`).
* **Integrità e Timeout (`REQ-OBB-16`):** `seq_cnt` ciclico (`1 ≤ Δ ≤ 127`) + **`CRC-8` end-to-end** (`poly = 0x07`, `init = 0x00`) calcolato su **`[id_lo, id_hi, B0..B(DLC-2)]`** dal produttore originale (`G0` incluso, mai ricalcolato da `ESP32-S3`). Timeout heartbeat **`60 ms`** (3 cicli da 20 ms) su `H7`/`G4`/`ESP32-S3`, freschezza BLE **`200 ms`**, watchdog attuazione su `G0` **`120 ms`**.
* **Analisi del Bus Load:** **`20.92%`** nominale (`52,300 bps` / `250,000 bps`, worst-case bit-stuffing; max **`24.7%`** con entrambi gli `ESTOP` ripetuti a 20 ms), ampiamente sotto la soglia del 40%.

### 3.2 Protocollo UART (`ESP32-S3 ↔ STM32G071`)
* `115200 bps`, `8N1`, pacchetti binari fino a **`14 byte`** (`SOF 0xAA 0x55 | CAN_ID (2B LE) | LEN | PAYLOAD (0..8 B) | CRC8_U`), codificati/decodificati tramite la FSM byte-oriented condivisa in `firmware/common/uart_bridge.c/.h`.
* **Failover & Watchdog:** `ESP32-S3` commuta master (`H7 ↔ G4`) dopo `> 60 ms` di silenzio e, su perdita totale `> 120 ms`, inietta `0x00B` (`STOP_COMM_LOST`) su UART verso `G0`; contemporaneamente `G0` azzera il PWM autonomamente dopo `> 120 ms` senza comandi validi.

---

## 4. Modellazione Comportamentale (UML e Stateflow) e Diversità di Progetto

* **Diagrammi UML (Visual Paradigm):**
  * `[TODO — M7: inserire Component Diagram, Deployment Diagram, Sequence Diagram consenso/E-Stop/failover, State Machine]`
* **Modelli MATLAB/Stateflow & Diversità di Livello 2 (`REQ-OBB-15`):**
  * **Diversità di Sviluppo Software:** la supervisione gerarchica (*Init / Normal / Degraded / Emergency*), il consenso distribuito `H7–G4` (con priorità decisionale ad `H7` in caso di disaccordo, isolamento di `G4` dopo 10 cicli consecutivi = `200 ms`) e il ciclo *Sense-Compute-Actuate* sono realizzati con **due modelli MATLAB/Stateflow indipendenti** generati con **Embedded Coder**: **`H7_Supervisor`** (sviluppato da Persona C, con mantenimento rotta via Heading PID + `MotionEC`) e **`G4_Supervisor`** (sviluppato indipendentemente da Persona B con struttura/gerarchia distinta, rotta basata su `yaw_rate` + encoder senza dipendere dal magnetometro di `H7`).
  * **Diversità Hardware e Sensoriale:** `STM32H725 + SPI5/MCP2515 + LSM6DSV16BX + ToF/Mag` contro `STM32G474RE + FDCAN1 + LSM6DSR (via G0) + 3× HC-SR04`.

---

## 5. Analisi FDIR (Fault Detection, Isolation and Recovery)

Matrice a **3 categorie** (Categoria A sicurezza attiva reversibile; Categoria B guasti critici → Safe Stop + `ESTOP`; Categoria C guasti non critici → Degradata `50%`/`30%`, dettagli in [`docs/ICD_MiniRover_V5.md`](../ICD_MiniRover_V5.md) §7):
1. **Failure singola board (`H7` o `G4`):** timeout `> 60 ms` (o 10 cicli di disaccordo) → Isolamento + **Modalità Degradata `50%`** (*fail-operational* simmetrico: il rover resta guidabile via 8BitDo `0x40B` in entrambi i casi).
2. **Failure doppia board (`H7` + `G4`):** nessun `0x209`/`0x20A` per `> 120 ms` → `0x00B` dal gateway + watchdog autonomo su `G0` → **Safe Stop**.
3. **Failure singolo attuatore (`G0`):** 1 encoder `≈ 0` con `|yaw_rate| > ω_th` → **Safe Stop** (`hard_lock = 1`).
4. **Failure doppio attuatore (`G0`):** `PA15_EN_FAULT == LOW` → **Safe Stop** (`hard_lock = 1`).
5. **Failure odometria (`G0`):** 1 encoder `≈ 0`/incoerente con `|yaw_rate| ≈ 0` → **Safe Stop** (`hard_lock = 1`).
6. **Failure IMU (singola vs. doppia):** guasto di una sola IMU (`G0` o `H7`) o mismatch `|pitch − pitch_h7| > 10°` → **Degradata `50%`** (usando l'IMU superstite); guasto **contemporaneo di entrambe** (`STOP_DUAL_IMU_FAULT`) → **Safe Stop** (`hard_lock = 1`).
7. **Perdita controllo remoto (8BitDo BLE):** `joy_valid = 0` (`> 200 ms` o disconnessione BLE) o timeout `0x40B` `> 60 ms` → `CMD_BRAKE_SMOOTH` fino a **Motori Fermi** (ripresa automatica alla riconnessione con stick centrato).
8. **Stallo/Avaria motori (`G0`):** `|v_ref| > 50 mm/s`, entrambi `|v_meas| < 10 mm/s`, `|yaw_rate| ≈ 0`, driver sano per `> 300 ms` → **Safe Stop** (`hard_lock = 1`).
9. **Allarme Termico (`G4`):** `≥ 50 °C` → **Degradata `50%`**; `≥ 60 °C` continui per `≥ 3.0 s` → `0x00A` (`STOP_THERMAL_CRIT`, riarmabile via `BTN2` sotto `47 °C`).
* **Protezione Batteria (`H7`):** `< 6.6 V` per `2.0 s` → Degradata `50%`; `< 6.0 V` → `0x009` (`STOP_BATTERY_CRIT`, `hard_lock = 1`).
* **Logging (`REQ-OPZ-01`):** poiché `STEVAL-ROBKIT1-1` non ha slot MicroSD on-board, il logging CSV su `H7` usa un lettore MicroSD SPI su bus separato dal `MCP2515` (o ring-buffer in RAM/NOR Flash `W25Q128JV` svuotato da `T_H7_SDLog`).

---

## 6. Cablaggio Hardware e Schemi Elettrici

* `[TODO — M4 / M8: inserire schema Fritzing completo, tabella connessioni verificata (G4 PA11/PA12 + PA8/9/10, ESP32-S3 GPIO4/5 con partitore 1k/2k + GPIO17/16, H7 SPI5 + HW-184 + isolamento J1), e foto/video del cablaggio fisico sul rover]`

---

## 7. Suite di Test (Unit, Integration e Fault Injection)

* **Unit Test (host PC):** suite `tests/unit_protocol/` già implementata per `CRC-8` end-to-end (ID 16-bit), freschezza `seq_cnt`, roundtrip dei frame V5.0 (`minirover.c/.h`) e framing UART 14 B (`uart_bridge.c/.h`). `[TODO — M6: aggiungere unit test EDC per PID, uniciclo, ToF 8×8 e tracking ostacolo in movimento]`
* **Integration Test & Fault Injection sul Rover:**
  * `[TODO — M7 / M8: tabella esiti test nominale, ostacoli statici/dinamici, stacco H7 e stacco G4 (fail-operational simmetrico), blocco ruota, test termico, disconnessione BLE 8BitDo, perdita gateway]`

---

## 8. Deliverable Correlati

* **Manualistica Tecnica (`docs/manuals/`):** Manuale di Montaggio Hardware, Manuale di Setup Software, Manuale Operativo Utente (incluso vincolo di superficie piana su caduta `H7`) `[TODO — M8]`.
* **Documentazione Codice & Packaging:** configurazione `Doxyfile` e script `tools/export_deliverables.py` già presenti nel repository; tutti i file sorgenti del team includono intestazione **`GPL-2.0-or-later`** + Doxygen e annotazione esplicita delle parti auto-generate (`cantools`, CubeMX, Embedded Coder).
* **Video Dimostrativo Finale:** `[TODO — M8: link/riferimento al video delle prove sul campo]`.
