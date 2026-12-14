# Relazione di Progetto — Advanced Embedded Systems (AES)
**Progetto:** Mini Rover ad Alta Affidabilità — System-of-Systems (`STEVAL-ROBKIT1` + `NUCLEO-G474RE` + `ESP32`)  
**Autori:** Team MiniRover *(inserire nomi e matricole)*  
**Versione:** 0.1 (Bozza strutturale)

---

## 1. Architettura di Sistema e Requisiti Congelati

### 1.1 Visione System-of-Systems (4 Nodi)
* **`STM32H725` (`STEVAL-ROBKIT1-1`):** Supervisore Primario (priorità nel consenso), `VL53L8CX` (ToF), `LIS2MDL` (Mag), SD Card (`REQ-OPZ-01`), interfaccia CAN via `SPI` + **`HW-184`** (`MCP2515` + `TJA1050`, quarzo `8 MHz`).
* **`STM32G474RE` (`NUCLEO-G474RE`):** Supervisore Secondario (sviluppato in diversità), 3× `HC-SR04`, sensore temperatura interno (`ADC1`), Joystick + pulsante E-Stop, `FDCAN1` (Classic CAN 2.0A) + **`WCMCU-2551`** (`MCP2551`).
* **`ESP32`:** Gateway deterministico `CAN (TWAI) ↔ UART` + **`WCMCU-2551`** (`MCP2551` con adattamento 5V→3.3V su `RXD`).
* **`STM32G071` (`STEVAL-ROBKIT1-2`):** Controllo motori basso livello (STSPIN, 2× encoder, IMU), comunicante via `UART` (`115200 bps`) con `ESP32`.

### 1.2 Giustificazione dei Parametri `[A SCELTA]` e `[DA DEFINIRE]`
*(Estratti dall'ICD v1.0 in `docs/ICD_MiniRover.md`)*
* **Joystick (`REQ-OBB-02/03/04`):** Opzione A (proporzionale diretta, deadzone ±5%) + 1 pulsante fisico di Stop di Emergenza.
* **Ostacolo in movimento (`REQ-OBB-14`, fascia `1.5–3.0 m`):** finestra temporale `T_mov_min = 150 ms`, `T_mov_max = 3000 ms` tra rilevazione su due sonar adiacenti (motivazione geometrica su corda a ±45° e ciclo TDM 90 ms).
* **Modalità Degradata (`REQ-OBB-17`):** limite velocità `v_max_deg = 50% · v_max_nom` (riduzione del 75% della componente cinetica dello spazio di arresto) + arresto diretto su ostacolo.
* **Soglie Termiche (`REQ-OBB-18`, Sez. 4.9) e Batteria:** Derating a `T_warn = 50 °C` *(da confermare rispetto a `T_idle`)*; Allarme Critico a `T_crit = 60 °C` continui per `T_dur = 3.0 s`. Soglia batteria `V_low` = `[TODO — M4: verificare pacco ROBKIT1]`.

---

## 2. Stato Globale e Partizionamento

*(Riferimento completo: Sezione 3 di `docs/ICD_MiniRover.md`)*
* **Partizione `G4`:** `joy_x`, `joy_y`, `joy_flags`, `sonar_front/left/right`, `temp_g4_cC`, `thermal_state`, proposta consenso `g4_*`.
* **Partizione `H7`:** `heading_cdeg`, `tof_front/left/right`, `tof_cliff_flag`, proposta consenso `h7_*`, comando master `0x030`.
* **Partizione `G0` (via `ESP32`):** `v_L_meas`, `v_R_meas`, `pitch_cdeg`, `roll_cdeg`, `yaw_rate`, `g0_status_bits`, `vbat_dV`.

---

## 3. Protocolli di Comunicazione Hard Real-Time

### 3.1 CAN Bus (Classic CAN 2.0A — `250 kbps`)
* **Prioritizzazione:** ID a 11 bit assegnati in ordine di criticità/deadline (`0x010` E-Stop → `0x020/0x021` Consenso → `0x030` Attuazione → `0x040/0x041` Telemetria G0 → `0x050/0x051` Joystick/Sonar → `0x060` ToF/Mag → `0x070` Diagnostica).
* **Integrità e Rilevazione Errori (`REQ-OBB-16`):** `seq_cnt` ciclico (heartbeat implicito) + `CRC-8` (polinomio `0x07`) su ogni frame + timeout watchdog `100 ms`.
* **Analisi del Bus Load:** carico periodico stimato ~**19.1%** a `250 kbps` (ampio margine sotto la soglia del 40%).

### 3.2 Protocollo UART (`ESP32 ↔ STM32G0`)
* `115200 bps`, `8N1`, pacchetti binari con `SOF (0xAA 0x55) + MSG_ID + LEN + PAYLOAD + CRC8`.
* Watchdog autonomo su `G0`: se mancano comandi `0x30` validi per `> 100 ms` → **Safe Stop** automatico.

---

## 4. Modellazione Comportamentale (UML e Stateflow) e Diversità di Progetto

* **Diagrammi UML (Visual Paradigm):**
  * `[TODO — M7: inserire Component Diagram, Deployment Diagram, Sequence Diagram consenso/E-Stop, State Machine]`
* **Modelli MATLAB/Stateflow:**
  * Logica di supervisione gerarchica (*Init / Normal / Degraded / Emergency_Stop*), consenso distribuito `H7–G4` (con priorità decisionale ad `H7` in caso di disaccordo) e ciclo *Sense-Compute-Actuate*.
* **Diversità di Livello 2 (`REQ-OBB-15`):**
  * **Hardware:** `STM32H725` (`SPI + MCP2515`) vs `STM32G474RE` (`FDCAN` nativo).
  * **Software / Sviluppo:** supervisore `H7` generato da **MATLAB/Stateflow + Embedded Coder** (sviluppato da Persona 1) vs supervisore `G4` **implementato manualmente in C** (sviluppato da Persona 3).

---

## 5. Analisi FDIR (Fault Detection, Isolation and Recovery)

Copertura completa dei **9 malfunzionamenti** di Sezione 4 (dettagli in `docs/ICD_MiniRover.md` §7):
1. Failure singola board (`H7` o `G4`) → Isolamento + **Modalità Degradata** (`50% v_max`, arresto diretto su ostacolo).
2. Failure doppia board (`H7` + `G4`) → Watchdog UART `> 100 ms` su `G0` → **Safe Stop**.
3. Failure singolo attuatore (`G0` / pin `PA15_EN_FAULT`) → **Safe Stop**.
4. Failure doppio attuatore (`G0`) → **Safe Stop**.
5. Failure odometria (encoder incoerenti/bloccati) → **Safe Stop**.
6. Failure IMU (`I2C2` / dati corrotti) → **Safe Stop**.
7. Perdita controllo remoto (Joystick invalido/timeout `0x050`) → **Motori Fermi**.
8. Stallo/Avaria motori (`v_ref ≠ 0` e `v_meas ≈ 0` per `> 300 ms`) → Taglio PWM + **Safe Stop**.
9. Allarme Termico (`G4` interno `> T_crit` per `≥ 3.0 s`) → **Safe Stop** (`> T_warn` → Derating).
* **Logging su Scheda SD (`REQ-OPZ-01`):** log CSV su `H7` di transizioni di stato, eventi ostacolo e codice guasto.

---

## 6. Cablaggio Hardware e Schemi Elettrici

* `[TODO — M4 / M8: inserire schema Fritzing completo, tabella connessioni 5V/3.3V con partitori, e foto/video del cablaggio fisico sul rover]`

---

## 7. Suite di Test (Unit, Integration e Fault Injection)

* **Unit Test (su PC e target):** `CRC-8`, pack/unpack CAN e UART, PID discreto, cinematica uniciclo, matrice ToF 8×8, logica ostacolo in movimento (`REQ-OBB-14`).
* **Integration Test & Fault Injection sul Rover:**
  * `[TODO — M7 / M8: tabella esiti test nominale, ostacoli statici/dinamici, stacco H7/G4, blocco ruota, test termico, perdita joystick]`

---

## 8. Deliverable Correlati

* **Manualistica Tecnica (`docs/manuals/`):** Manuale di Montaggio Hardware, Manuale di Setup Software, Manuale Operativo Utente `[TODO — M8]`.
* **Documentazione Codice:** generata automaticamente tramite **Doxygen**; tutti i file sorgenti includono intestazione **GPLv2+** e annotazione delle parti auto-generate.
* **Video Dimostrativo Finale:** `[TODO — M8: link/riferimento al video delle prove sul campo]`.
