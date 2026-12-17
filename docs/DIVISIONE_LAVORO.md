# Divisione del Lavoro — Team Mini Rover (RTSA / EDC / AES)
**Target consegna:** metà gennaio  
**Strategia:** 3 banchi paralleli senza conflitti hardware + integrazione progressiva (**M1 → M8**).

---

## 1. I 3 Ruoli (Hardware, Cartelle, Responsabilità)

### Persona A — `[Nome]` · Motori `STM32G071` & Controllo (EDC)
* **Hardware sul banco:** Base motori `STEVAL-ROBKIT1-2` (`STM32G071`, motori STSPIN, 2× encoder, IMU).
* **Cartelle Git:** `firmware/stm32g0_motors/`, `matlab_edc/`
* **Branch Git:** `feat/g0-motors`
* **Esame che guida:** **EDC** *(+ FreeRTOS su `G0` per RTSA)*

### Persona B — `[Nome]` · Sensori `NUCLEO-G4` & Rete `ESP32` / CAN
* **Hardware sul banco:** `NUCLEO-G474RE` + `ESP32` + 2× `WCMCU-2551` + 3× `HC-SR04` + Joystick.
* **Cartelle Git:** `firmware/stm32g4_supervisor/`, `firmware/esp32_gateway/`
* **Branch Git:** `feat/g4-can-esp32`
* **Esame che guida:** **Rete/HW/Fritzing/Manuali AES** + **Supervisore `G4` in C manuale** *(diversità!)*

### Persona C — `[Nome]` · Protocollo `common/`, `STM32H7` & RTSA / Stateflow
* **Hardware sul banco:** Scheda `STEVAL-ROBKIT1-1` (`STM32H725`: ToF `VL53L8CX`, Mag `LIS2MDL`, SD) + `HW-184` (`MCP2515` + `TJA1050`).
* **Cartelle Git:** `firmware/common/`, `firmware/stm32h7_supervisor/`
* **Branch Git:** `feat/h7-common`
* **Esame che guida:** **RTSA** *(analisi schedulabilità + Trace)* + **UML / Stateflow `H7`** *(AES)*

> **Perché questa divisione funziona:**
> 1. Nessuno aspetta l'hardware di un altro: `G0`, `G4+ESP32` e `H7/PC` procedono in parallelo.
> 2. Avere **Persona C** su `H7` (Stateflow/Embedded Coder) e **Persona B** su `G4` (C scritto a mano) realizza automaticamente la **diversità di progetto di livello 2** (`REQ-OBB-15`).

---

## 2. Obiettivi di QUESTA SETTIMANA (7 – 13 Dicembre)

### Persona A (`G0` + EDC)
- [ ] **M1a:** Verificare entrambi gli encoder a mano in Live Expressions (`TIM2->CNT`, `TIM3->CNT` ≈ `1060` tick/giro) e far girare i 2 motori a vuoto.
- [ ] **M1b:** Registrare il CSV della risposta al gradino open-loop (`PWM` fisso, velocità **grezza** ogni `10 ms`, a vuoto e a terra) e identificare $G(s) = K/(\tau s + 1)$ in MATLAB.
- [ ] **M2:** Progettare il PID discreto (`Ts = 10 ms`, Clamping Anti-Windup) + modello uniciclo + rampa smooth, e portarli dentro **FreeRTOS** su `G0`.
- [ ] Aggiornare `docs/official/Relazione_EDC.md` (§2, §3, §5).

### Persona B (`G4` + `ESP32` + Rete)
- [ ] Su `NUCLEO-G474RE`: leggere **sensore temperatura interno** (`ADC1`, segnare `T_idle` a riposo) e i **3× `HC-SR04`** uno alla volta ogni `30 ms` (TDM anti-crosstalk).
- [ ] Accendere il **CAN Bus (`250 kbps`, Classic CAN 2.0A)** tra `G4` (`FDCAN1`) ed `ESP32` (`TWAI`) usando i 2 `WCMCU-2551` e verificare **60 Ω** tra `CANH` e `CANL` a schede spente.
- [ ] Impostare la **UART (`115200 bps`)** sull'`ESP32` pronta per parlare con `G0`.
- [ ] Collegare **Joystick** (Opzione A proporzionale) + pulsante **E-Stop** su `G4` e creare la base FreeRTOS su `G4`.

### Persona C (`common/` + `H7` + RTSA)
- [x] Scrivere in `firmware/common/` gli header/sorgenti condivisi (`rover_protocol.h`, `minirover.c/.h`, `rover_crc8.c/.h`, `uart_bridge.c/.h`) basati su `docs/ICD_MiniRover_V5.md` e `docs/minirover.dbc`.
- [ ] Analizzare `reference_st/STSW-ROBKIT1-V2.1.0/STSW-ROBKIT1-1` (`Robkit_Control` su `H7`): verificare driver ToF `VL53L8CX`, Mag `LIS2MDL`, `MotionEC` e pin **SPI liberi** per `HW-184` (quarzo **8 MHz**, 250 kbps).
- [ ] Scrivere il modulo C puro **ToF 8×8 a 3 zone + Cliff 25 cm** (EDC §6).
- [ ] Avviare la bozza **Stateflow** (`INIT / NORMAL / DEGRADED / ESTOP`) e lo script di schedulabilità **RTSA**.

---

## 3. Checkpoint di Sincronizzazione

* **Mercoledì 9 Dicembre (15 min):**
  * **A** ha il CSV del gradino motori; **B** fa ping-pong CAN `G4 ↔ ESP32`; **C** ha pushato `firmware/common/` su `main`.
* **Lunedì 14 Dicembre (1 ora al banco — Integrazione M4 + M5):**
  * Si collegano i 2 fili UART `ESP32 ↔ G0`: **il rover si guida fisicamente col joystick via CAN!**

---

## 4. Orizzonte fino a Metà Gennaio

| Periodo | Traguardo del Team |
| :--- | :--- |
| **14 – 20 Dic** | **M3 + M4 + M5:** Rover guidabile col joystick + IMU Pitch/Roll (`±20°`) e odometria su `G0` + prime misure WCET per **RTSA**. |
| **21 – 23 Dic** | **M6:** 3× Sonar su `G4` (stop `< 70 cm` + ostacolo in movimento `1.5–3 m`) + `H7` sul CAN con ToF/Mag + **Chiusura EDC**. |
| **24 – 31 Dic** *(da casa)* | **Modelli & Doc:** chiusura **Relazione RTSA**, **Relazione EDC**, UML + Stateflow `H7` (C), supervisore `G4` in C manuale (B), bozza 3 manuali. |
| **1 – 8 Gen** | **M7:** Integrazione consenso `H7–G4`, test dei **9 guasti (FDIR)**, Modalità Degradata (`50% v_max`), SD logging. |
| **9 – 15 Gen** | **M8:** Trace finali **RTSA** (`#define RTSA_STUB_MODE`), Fritzing, Doxygen + GPLv2, chiusura **Relazione AES**, video dimostrativo. |

---

## 5. Promemoria Tecnici Obbligatori (Zero danni!)

1. **5 V → 3.3 V su `ESP32`:** l'ESP32 **NON è 5V-tolerant** → mettere partitore **`1 kΩ + 2 kΩ`** (o level shifter) tra `WCMCU-2551 RXD` e `ESP32 GPIO`.
2. **Quarzo `8.000 MHz` su `HW-184` (`H7`):** configurare `MCP2515` per **8 MHz** (non 16 MHz!) a `250 kbps` e verificare pin `FT` / level shifter su `MISO` e `INT`.
3. **Un solo riferimento per tutti:** `docs/ICD_MiniRover_V5.md` (frame CAN/UART, soglie, Task Set). Non modificare file dentro `reference_st/`.
4. **Header GPLv2 + Doxygen:** usare `docs/template_header.h` all'inizio di ogni nuovo file `.c`/`.h`.
