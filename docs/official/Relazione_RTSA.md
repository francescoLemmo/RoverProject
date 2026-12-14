# Relazione di Progetto — Real-Time Systems and Applications (RTSA)
**Progetto:** Mini Rover ad Alta Affidabilità (`STEVAL-ROBKIT1` + `NUCLEO-G474RE` + `ESP32`)  
**Autori:** Team MiniRover *(inserire nomi e matricole)*  
**Versione:** 0.1 (Bozza strutturale)

---

## 1. Introduzione e Architettura del Sistema Real-Time

*Obiettivo:* progettazione, analisi teorica di schedulabilità e validazione empirica dell'architettura temporale basata su **FreeRTOS** sulle tre MCU STM32 del sistema distribuito (`STM32H725`, `STM32G474RE`, `STM32G071`), utilizzando **stub temporizzati** (`#define RTSA_STUB_MODE`) al posto della logica applicativa finale.

* **MCU 1 — `STM32H725IGT6` (`STEVAL-ROBKIT1-1`):** Supervisore primario, acquisizione ToF/Magnetometro, consenso CAN, SD logging.
* **MCU 2 — `STM32G474RE` (`NUCLEO-G474RE`):** Supervisore secondario (in diversità), acquisizione Joystick, 3× Sonar `HC-SR04` (TDM), sensore temperatura interno, `FDCAN1`.
* **MCU 3 — `STM32G071CBT6` (`STEVAL-ROBKIT1-2`):** Controllo motori di basso livello (`Ts = 10 ms`), lettura encoder e IMU, comunicazione UART verso `ESP32`.
* **Configurazione Kernel FreeRTOS:**
  * Tick rate: `configTICK_RATE_HZ = 1000` (risoluzione `1 ms`).
  * Politica di schedulazione: **Priority-based Preemptive** (`configUSE_PREEMPTION = 1`), assegnazione priorità **Deadline / Rate Monotonic** con priorità massima riservata agli eventi sporadici di sicurezza (*Emergency Stop*).
  * Timebase HAL: timer hardware dedicato (es. `TIM6`/`TIM7`), riservando `SysTick` al kernel FreeRTOS.
  * Gestione RAM su `STM32G071` (36 KB SRAM): `[TODO — M2: documentare configTOTAL_HEAP_SIZE e stack di ogni task]`.

---

## 2. Definizione del Task Set

### 2.1 Nodo `STM32G071` (Attuazione)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_G0_Emergency` | Sporadico | — *(evento)* | 5 ms | 5 (Max) | Arresto immediato PWM su `0x10`, timeout UART > 100 ms, `|Pitch| > 20°` o stallo |
| `T_G0_MotorPID` | Periodico | 10 ms | 10 ms | 4 | Lettura encoder (`TIM2`/`TIM3`), uniciclo, 2× PID discreti + rampa, PWM STSPIN |
| `T_G0_IMU` | Periodico | 20 ms | 20 ms | 3 | Acquisizione IMU `I2C2`, stima Pitch/Roll, check soglia `±20°` |
| `T_G0_UART_Rx` | Sporadico | *(~20 ms)* | 10 ms | 3 | Risvegliato da ISR UART, verifica CRC8, aggiornamento setpoint e watchdog |
| `T_G0_UART_Tx` | Periodico | 20 ms | 20 ms | 2 | Invio telemetria (`0x40` Odom + `0x41` IMU) verso `ESP32` |

### 2.2 Nodo `STM32H725` (Supervisore Primario)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_H7_Emergency` | Sporadico | — *(evento)* | 10 ms | 6 (Max) | Invio `0x010` (`CAN_ESTOP`), stop `0x030`, sospensione task non critici |
| `T_H7_CAN_Rx` | Sporadico | *(ISR INT)* | 10 ms | 5 | Lettura `MCP2515` via SPI, verifica CRC8/`seq_cnt`, aggiornamento Stato Globale |
| `T_H7_Supervisor` | Periodico | 20 ms | 20 ms | 4 | Ciclo *Sense-Compute-Actuate* (Stateflow, consenso H7–G4, Heading PID) → `0x020`/`0x030` |
| `T_H7_ToF_Mag` | Periodico | 50 ms | 50 ms | 3 | Acquisizione `VL53L8CX` (8×8 → 3 zone + cliff) e `LIS2MDL` → `0x060` |
| `T_H7_Health` | Periodico | 100 ms | 100 ms | 2 | Monitoraggio heartbeat `G4`/`G0`, transizione verso Modalità Degradata |
| `T_H7_SDLog` | Periodico | 200 ms | 200 ms | 1 (Min) | Logging CSV su scheda SD *(non critico, sospendibile)* |

### 2.3 Nodo `STM32G474RE` (Supervisore Secondario)

| Task | Tipo | Periodo $T_i$ | Deadline $D_i$ | Priorità | Stub / Funzione prevista |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_G4_Emergency` | Sporadico | — *(evento)* | 10 ms | 6 (Max) | Pulsante E-Stop, `0x010`, ostacolo `< 70 cm`, Allarme Termico critico |
| `T_G4_CAN_Rx` | Sporadico | *(ISR FDCAN)* | 10 ms | 5 | Lettura FIFO `FDCAN1`, verifica CRC8/`seq_cnt`, aggiornamento Stato Globale |
| `T_G4_Joy_Superv` | Periodico | 20 ms | 20 ms | 4 | Lettura Joystick (`0x050`), supervisione in diversità (`0x021`), controllo `0x030` in Degradata |
| `T_G4_Sonar_TDM` | Periodico | 30 ms | 30 ms | 3 | Trigger sequenziale 1 sonar/ciclo (`L → F → R`, ciclo 90 ms) + tracking ostacolo → `0x051` |
| `T_G4_Temp_Health` | Periodico | 200 ms | 200 ms | 2 | Lettura temp interna `ADC1` (timer `3.0 s` critico), monitor heartbeat `H7`/`G0` → `0x070` |

---

## 3. Stima dei WCET e Implementazione degli Stub

`[TODO — M2 / M5 / M6: completare le misure reali sul target tramite contatore cicli DWT->CYCCNT o toggle GPIO su oscilloscopio]`

| MCU | Task | $T_i$ (ms) | $WCET_i$ stimato (µs) | $WCET_i$ misurato (µs) | Budget Stub (µs) | Utilizzo $C_i / T_i$ |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `G0` | `T_G0_MotorPID` | 10 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G0` | `T_G0_IMU` | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G0` | `T_G0_UART_Tx` | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_Supervisor` | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `H7` | `T_H7_ToF_Mag` | 50 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G4` | `T_G4_Joy_Superv` | 20 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| `G4` | `T_G4_Sonar_TDM` | 30 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |

---

## 4. Vincoli di Precedenza e Meccanismi di Sincronizzazione

* **Ciclo *Sense → Compute → Actuate* (`H7` e `G4`):** sincronizzato tramite `xTaskNotifyGive` / `Event Groups` tra `CAN_Rx` / acquisizione sensori e `Supervisor`, con protezione dello Stato Globale tramite **Mutex con Priority Inheritance** (`xSemaphoreCreateMutex`) per prevenire *Priority Inversion*.
* **Sequenziamento 3× Sonar (`G4`):** vincolo hardware anti-crosstalk realizzato con macchina a stati TDM (`Left → Front → Right`) dentro `T_G4_Sonar_TDM` (periodo 30 ms) + ISR Timer Input Capture che notifica il completamento dell'eco.
* **Catena `IMU → UART_Tx` (`G0`):** `T_G0_IMU` rilascia una *Task Notification* a `T_G0_UART_Tx` a fine lettura per inviare telemetria sempre fresca.

`[TODO — M8: inserire diagramma delle precedenze e diagramma temporale Gantt]`

---

## 5. Gestione dei Modi Operativi e Preemption

### 5.1 Stato Normale → Stato Degradato
* **Trigger:** timeout heartbeat partner (`> 100 ms`), warning termico (`T > 50 °C`) o batteria bassa.
* **Azioni sui task:** la board superstite impone `v_max_deg = 50%`, disabilita i rami di evitamento dinamico e (su `H7`) riduce/sospende i task a bassa priorità se necessario.

### 5.2 Stato di Emergenza (*Emergency Stop*)
* **Trigger:** pulsante E-Stop, frame `0x010`, guasto critico (Sez. 4), `|Pitch| > 20°`, ostacolo `< 70 cm` / cliff.
* **Preemption & Descheduling:** il task `T_*_Emergency` (priorità massima) prelaziona immediatamente qualsiasi task ordinario, taglia il PWM/invia `0x010`, sospende i task non critici (`vTaskSuspend` su `T_H7_SDLog` dopo flush dell'evento di fault).
* **Protocollo di Ripristino:** il rientro in Stato Normale è consentito solo a veicolo fermo (`v = 0`), joystick in zona neutra (`0%`), assenza di fault attivi e comando esplicito di reset.

---

## 6. Analisi Formale di Schedulabilità

* **Test Utilization Bound (Liu & Layland per RM):**
  $$U = \sum_{i=1}^{n} \frac{C_i}{T_i} \le n \left(2^{1/n} - 1\right)$$
* **Response Time Analysis (RTA)** (con inclusione del blocking time $B_i$ sui mutex e degli eventi sporadici):
  $$R_i^{(k+1)} = C_i + B_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(k)}}{T_j} \right\rceil C_j \le D_i$$

`[TODO — M8: inserire tabelle numeriche finali per G0, G4 e H7 generate dallo script di verifica]`

---

## 7. Validazione Empirica sul Target Reale

`[TODO — M8: inserire screenshot e analisi dei tracciati FreeRTOS Trace / SystemView / Logic Analyzer su G0, G4 e H7, dimostrando assenza di deadline miss in Stato Normale, Degradato ed Emergency Stop]`
