# Guida Operativa del Team — Mini Rover (RTSA / EDC / AES)

Questo documento è la **mappa condivisa** per tutti e 3 i membri del team. L'obiettivo è lavorare in modo incrementale (**far funzionare il rover un pezzo alla volta**) usando **un unico repository**, così da coprire contemporaneamente **RTSA**, **EDC** e **AES** senza rifare il lavoro due volte.

---

## 1. Come lavoriamo insieme (Regole d'oro)

1. **Cartella di lavoro:** tenere il progetto in un percorso corto **senza spazi né accenti** (es. `C:\RoverProject`) per evitare errori di STM32CubeIDE / GCC su Windows.
2. **`reference_st/` è in SOLA LETTURA:** contiene il firmware ufficiale ST (`STSW-ROBKIT1-V2.1.0`). Non modificarlo e non fare *Generate Code* lì dentro: tutte le nostre modifiche vanno in `firmware/`.
3. **Documento tecnico unico di riferimento:** tutte le scelte (periodi, frame CAN/UART, soglie, Task Set) vivono in [`ICD_MiniRover_V5.md`](./ICD_MiniRover_V5.md). Prima di cambiare un ID CAN, un periodo o una soglia, si aggiorna l'ICD e si avvisa il team.
4. **Doxygen + GPLv2 dal giorno 1:** ogni nuovo file `.c`/`.h` parte copiando l'intestazione in [`template_header.h`](./template_header.h) (indicare sempre se il file è scritto a mano o auto-generato da CubeMX / Embedded Coder).
5. **Un solo codice per RTSA e AES (`#ifdef RTSA_STUB_MODE`):** dentro i task FreeRTOS chiamiamo le funzioni reali di controllo/Stateflow, ma racchiuse in `#ifdef RTSA_STUB_MODE` per poter compilare istantaneamente la versione a stub temporizzati richiesta da RTSA.

---

## 2. Divisione dei Ruoli (Team da 3)

Dividere **`H7`** e **`G4`** su due persone diverse realizza in modo naturale e dimostrabile la **diversità di progetto di livello 2** richiesta da `REQ-OBB-15`.

| Membro | Schede / Hardware | Focus Principale | Deliverable che guida |
| :--- | :--- | :--- | :--- |
| **Persona 1** | `STM32H725` (`STEVAL-ROBKIT1-1`) + `HW-184` (`MCP2515` + `TJA1050`) | FreeRTOS globale, ToF `VL53L8CX`, Mag `LIS2MDL`, SD logging, **Stateflow** su `H7` | **Relazione RTSA** + UML/Stateflow AES |
| **Persona 2** | `STM32G071` (`STEVAL-ROBKIT1-2`: motori, encoder, IMU) | Identificazione $G(s)$, PID `10 ms`, uniciclo, odometria + MotionEC, rampa frenata, Pitch/Roll | **Relazione EDC** + firmware `G0` |
| **Persona 3** | `NUCLEO-G474RE` + `ESP32` + 2× `WCMCU-2551` (`MCP2551`) | 3× `HC-SR04`, temp interna `G4`, Joystick, gateway `ESP32`, protocollo CAN/UART, **supervisore `G4` in C manuale** | Cablaggio/Fritzing + Manuali + parte rete/FDIR **AES** |

---

## 3. Scaletta Progressiva (8 Mini-Milestone)

Ogni milestone produce qualcosa di verificabile sul rover e riempie una sezione delle 3 relazioni ufficiali in `docs/official/`:

- [ ] **M1 — Ruote & Encoder vivi (`G0`):** verifica encoder a mano (~1060 tick/giro) + acquisizione CSV gradino open-loop. *(→ Relazione EDC §2)*
- [ ] **M2 — Motori controllati (`G0`):** PID discreto `10 ms` con anti-windup + uniciclo + rampa smooth dentro FreeRTOS su `G0`. *(→ Relazione EDC §3–5, RTSA §2)*
- [ ] **M3 — IMU & Odometria (`G0`):** lettura `LSM6DSR/LSM6DSV16BX`, Pitch/Roll (`±20°`) e odometria Midpoint. *(→ Relazione EDC §4, §7)*
- [ ] **M4 — Bus vivo (`G4 ↔ CAN ↔ ESP32 ↔ UART ↔ G0`):** accensione CAN `250 kbps` e bridge `ESP32`; comando velocità da `G4` verso `G0`. *(→ Relazione AES §3)*
- [ ] **M5 — Guida manuale (`G4`):** integrazione Joystick (Opzione A proporzionale) + pulsante E-Stop. *(→ Relazione AES §1, RTSA §2)*
- [ ] **M6 — Percezione ostacoli (`G4` + `H7`):** 3× `HC-SR04` in TDM (`30 ms`/ping) + temp interna su `G4`; `H7` sul CAN con ToF 8×8 (3 zone + cliff 25 cm) e Mag/MotionEC. *(→ Relazione EDC §6, AES §2)*
- [ ] **M7 — Ridondanza & FDIR (`H7` Stateflow + `G4` C):** consenso H7–G4, isolamento guasti (9 casi), Modalità Degradata (`50% v_max`), SD logging. *(→ Relazione AES §4–5)*
- [ ] **M8 — Estrazione & Consegna:** Trace FreeRTOS con `RTSA_STUB_MODE`, Unit/Integration Test, Fritzing, Doxygen/GPLv2, manuali e video finale. *(→ Chiusura 3 Relazioni)*

---

## 4. Promemoria Hardware Salvavita (Leggere PRIMA di cablare!)

* **Moduli CAN:**
  * `NUCLEO-G474RE` (`FDCAN1`, **Classic CAN 2.0A**, 250 kbps) → **`WCMCU-2551`** (`MCP2551`).
  * `ESP32` (`TWAI`, 250 kbps) → **`WCMCU-2551`** (`MCP2551`). **OBBLIGATORIO partitore `1 kΩ + 2 kΩ` (o level shifter) su `MCP2551 RXD → ESP32`** perché l'ESP32 NON è 5V-tolerant!
  * `STM32H725` (`SPI`) → **`HW-184`** (`MCP2515` + `TJA1050`, quarzo **8.000 MHz**). Verificare pin `FT` o mettere level shifter su `MISO`/`INT`.
  * **Terminazione CAN:** misurare **60 Ω** tra `CANH` e `CANL` a schede spente.
* **3× Sonar `HC-SR04` su `G4`:** alimentazione **5 V**, `ECHO` a 5 V (usare pin `FT` o partitore), campionati **uno alla volta ogni 30 ms** (`L → F → R`).
* **Dati reali già verificati nel firmware ST di `STM32G071` (`Robkit_MotorCtrl`):**
  * Encoder: **`1060` tick/giro** · Raggio ruota: **`3.25 cm`** · Carreggiata: **`11.5 cm`** · `PWM_MAX = 49959`.
  * Motore DX: `TIM1_CH1` (PWM), `PB10` (Dir, `SET`=avanti), `TIM2` (Enc).
  * Motore SX: `TIM16_CH1` (PWM), `PB11` (Dir, `RESET`=avanti), `TIM3` (Enc).
  * Fault hardware STSPIN: **`PA15`** · `STBY_RESET`: **`PD2`** · Sampling timer: **`TIM17`** (`100 Hz` = `10 ms`).

---

## 5. Dove si scrivono i documenti ufficiali

Le basi delle 3 relazioni sono già pronte e vanno aggiornate man mano che si chiudono le milestone:
* [`docs/official/Relazione_RTSA.md`](./official/Relazione_RTSA.md)
* [`docs/official/Relazione_EDC.md`](./official/Relazione_EDC.md)
* [`docs/official/Relazione_AES.md`](./official/Relazione_AES.md)
