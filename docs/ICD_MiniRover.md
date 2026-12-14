# Interface Control Document (ICD) — Mini Rover ad Alta Affidabilità
**Versione:** 2.0 (Congelata — Revisione Completa 7 Blocchi)  
**Ambito:** Specifica unica di riferimento per **RTSA**, **EDC**, **AES** e database **`minirover.dbc`**.

---

## 1. Identità dei Nodi, Architettura Hardware & Schema ID CAN

### 1.1 Tabella Univoca dei `Node ID` (3 bit, `0..7`)

> Per sicurezza (*safety-critical*), `0` è riservato a `NODE_NONE` affinché nessun buffer azzerato possa essere interpretato come un nodo valido. Inoltre `NODE_H7 (1) < NODE_G4 (2)` riflette la priorità decisionale di `H7` su `G4`.

| `Node ID` | Binario (3 bit) | Nome Simbolico | Scheda / Ruolo | Sul CAN fisico? |
| :-: | :-: | :--- | :--- | :-: |
| **`0`** | `000` | `NODE_NONE` | Riservato / Invalido | — |
| **`1`** | `001` | `NODE_H7` | Supervisore Primario (`STM32H725IGT6` — `STEVAL-ROBKIT1-1`) | Sì (`SPI` → `HW-184`) |
| **`2`** | `010` | `NODE_G4` | Supervisore Secondario (`NUCLEO-G474RE`) | Sì (`FDCAN1` → `WCMCU-2551`) |
| **`3`** | `011` | `NODE_ESP32` | Gateway `CAN ↔ UART` (`ESP32`) | Sì (`TWAI` → `WCMCU-2551`) |
| **`4`** | `100` | `NODE_G0` | Attuazione Motori/IMU (`STM32G071CBT6` — `STEVAL-ROBKIT1-2`) | No *(dietro `ESP32` via UART)* |
| `7` | `111` | `NODE_BROADCAST` | *(Opzionale: destinazione broadcast logica)* | — |

*(Convenzione sorgente: quando `ESP32` inoltra telemetria prodotta da `G0` usa `SRC_NODE = 4 (NODE_G0)`; quando trasmette diagnostica propria del gateway usa `SRC_NODE = 3 (NODE_ESP32)`.)*

### 1.2 Architettura degli ID CAN a 11 bit (Strutturata, Anti-Collisione)

```text
Bit:  10  9  8  |  7  6  5  4  3  |  2  1  0
     +----------+-----------------+----------+
     | PRIORITY |    MSG_TYPE     | SRC_NODE |
     |  (3 bit) |     (5 bit)     |  (3 bit) |
     +----------+-----------------+----------+
```

$$\text{CAN\_ID} = (\text{PRIORITY} \ll 8) \mid (\text{MSG\_TYPE} \ll 3) \mid \text{SRC\_NODE}$$

* **Classi `PRIORITY` (arbitraggio hardware CAN — valore più basso = priorità più alta):**
  * `0` = Emergency Stop (sporadico)
  * `1` = Consenso & Supervisione `H7 ↔ G4`
  * `2` = Comandi Attuazione Motori
  * `3` = Telemetria Critica `G0` (Odometria, IMU, Posa)
  * `4` = Input Utente & Sensori Percezione (Joystick, Sonar, ToF/Mag)
  * `5` = Diagnostica & Salute (`G4` Termico, `ESP32` Gateway)
* **Vantaggi:** zero collisioni possibili fra trasmettitori diversi, `SRC_NODE` leggibile direttamente da `CAN_ID & 0x07` (zero byte sprecati nel payload), filtri hardware immediati per classe o nodo.

### 1.3 Checklist Elettrica e Fisica Obbligatoria

1. **Standard fisico CAN:** Classic CAN 2.0A (ID 11 bit, max 8 byte), **`250 kbps`**, **Sample Point = `75%`**, Little-Endian.
   * `NUCLEO-G474RE`: `FDCAN1` su `PB8`/`PB9` (`FDCAN_FRAME_CLASSIC`), quarzo **`HSE 24 MHz`** → `Prescaler = 6`, `Seg1 = 11`, `Seg2 = 4`, `SJW = 1` *(validato in Loopback)*.
   * `STM32H725` + **`HW-184`** (`MCP2515` + `TJA1050`): **quarzo `8.000 MHz`** → `BRP = 0` (`16 TQ/bit`), `Sync=1, Prop=5, PS1=6, PS2=4`, `SJW=1` (`CNF1=0x00, CNF2=0xAC, CNF3=0x03`).
   * `ESP32` (`TWAI`) + **`WCMCU-2551`** (`MCP2551`): `250 kbps`, Sample Point `75%`.
2. **Adattamento 5 V → 3.3 V (OBBLIGATORIO):**
   * `WCMCU-2551` (`MCP2551`) e `HW-184` (`TJA1050`) richiedono **VCC = 5 V** → `RXD`, `MISO` e `INT` escono a **5 V**.
   * **Su `ESP32` (NON 5V-tolerant):** partitore **`1 kΩ + 2 kΩ`** (o level shifter) su `MCP2551 RXD → ESP32 GPIO`.
   * **Su `H7` (`HW-184`):** verificare pin `FT` (5V-tolerant) o mettere level shifter su `MISO` e `INT`.
   * **Su `G4` (`WCMCU-2551` + 3× `HC-SR04`):** usare pin `FT` (`PB8/PB9` per CAN, `PA8/PA9/PA10` per `ECHO` dei 3 sonar) o partitori `1 kΩ + 2 kΩ`.
3. **Terminazione bus CAN:** verificare **`60 Ω`** tra `CANH` e `CANL` a schede spente (due `120 Ω` alle estremità).
4. **3× Sonar `HC-SR04` su `G4`:** campionati in **Time-Division Multiplexing (TDM)** uno alla volta ogni **`30 ms`** (`Left → Front → Right`, ciclo completo **`90 ms`**) per evitare crosstalk acustico.
5. **Parametri meccanici reali verificati in `STSW-ROBKIT1-2` (`encoder.h`):**
   * Raggio ruota `r = 3.25 cm` · Carreggiata `L = 11.5 cm` · Encoder `1060` tick/giro · `PWM_MAX = 49959` · Velocità max fisica motori `≈ 0.81 m/s` (deadzone sotto ~20% PWM).

---

## 2. Decisioni Progettuali Congelate (`[A SCELTA]` e `[DA DEFINIRE]`)

| Requisito | Parametro / Scelta | Valore Congelato | Stato / Motivazione |
| :--- | :--- | :--- | :--- |
| Cinematica | Velocità nominali e frenata | `v_max_nom ≈ 0.60 m/s`, `w_max_nom ≈ 3.0 rad/s`, `a_max ≈ 0.80 m/s²` | **PROVVISORI (`TBD`):** valori indicativi da confermare dopo l'identificazione sperimentale dei motori su `G0` (M1/EDC). |
| `REQ-OBB-03` | Semantica Joystick | **Opzione A** (proporzionale diretta, deadzone `±5%`) | Rilascio levetta = velocità nulla (*fail-safe* naturale). |
| `REQ-OBB-02/04` | Pulsanti Joystick | **Pulsante 1:** Emergency Stop · **Pulsante 2 (`btn_aux`):** *provvisorio (TBD)* | Bit già riservato nel protocollo (es. Reset emergenza / arresto ordinario). |
| `REQ-OBB-10/12` | Soglia ostacolo FERMO frontale | **`d_stop_front = 100 cm`** *(o ToF `< 25 cm`)* | Avvia frenata smooth così da fermarsi prima della fascia d'emergenza `70–75 cm`. |
| `REQ-OBB-11/14` | Emergenza & Evitamento Sonar | Emergenza **`< 70 cm`** (qualsiasi sonar); evitamento dinamico **`1.5–3.0 m`** (arresto rigido `< 75 cm`) con finestra **`T_mov_min = 150 ms`**, **`T_mov_max = 3000 ms`** | `150 ms` (> ciclo TDM `90 ms`) filtra ostacoli larghi statici; `3000 ms` copre velocità trasversali `0.4–3.0 m/s` su fasci a `±45°`. |
| `REQ-OBB-19`/EDC | ToF 8×8 & IMU | ToF: 3 zone (`L:0..1, F:2..5, R:6..7`), evasione **`< 15 cm`**, Cliff **`> 25 cm`**. IMU: **`Pitch > +20°`** arresto, **`Pitch < -20°`** frenata dinamica. | Fissi da specifiche EDC; coordinati con i sonar (corto vs medio raggio). |
| `REQ-OBB-17` | Modalità Degradata (standard) | **`v_max_deg = 50% · v_max_nom`** (`w_max_deg = 50% · w_max_nom`) + arresto diretto su ostacoli | Riduce del **75%** la componente cinetica dello spazio d'arresto. |
| `REQ-OBB-18` & Sez. 4.9 | Soglie Termiche (`G4` interno) | **Warning/Derating:** `T_warn = 50 °C`<br>**Critico (Safe Stop):** `T_crit = 60 °C` continui per **`T_dur = 3.0 s`** | Calibrate su **`T_idle ≈ 25 °C`** misurata su `NUCLEO-G474RE` (`+25 °C` / `+35 °C`, sicure rispetto a 85 °C e testabili in lab). |
| `REQ-OBB-18` | Soglia Minima Batteria | **`V_bat_low = TBD`** (~20% carica residua) | Da fissare appena verificato il pacco batterie e il canale `VBAT_ADC` del `ROBKIT1`. |
| Diagnostica | Timeout Guasti | Heartbeat CAN/UART/Joystick: **`100 ms`** (5 cicli da 20 ms)<br>Stallo motori: `abs(v_ref) > 50 mm/s` e `abs(v_meas) < 10 mm/s` per **`300 ms`** | Bilancia reattività di sicurezza ed immunità a singoli glitch. |
| Requisiti Opzionali | Scope | **INCLUSI:** `REQ-OPZ-01` (SD log), `REQ-OPZ-02` (Frenata smooth), **`REQ-OPZ-05`** (Derating combinato guasti non critici)<br>**Bassa priorità (successivi):** `REQ-OPZ-03`, `REQ-OPZ-04` | Bit `rev_unlock_rsv` e `rev_direct_rsv` già riservati nel `.dbc` per futura estensione senza rotture. |

---

## 3. Stato Globale, Partizionamento & `enum` / Bitmask Ufficiali

### 3.1 `enum` Ufficiali (1:1 con `VAL_` in `minirover.dbc`)

1. **`SystemMode_t` (2 bit, `0..3`):**
   * `0 = SYS_MODE_INIT` · `1 = SYS_MODE_NORMAL` · `2 = SYS_MODE_DEGRADED` · `3 = SYS_MODE_EMERGENCY`
2. **`DeratingLevel_t` (2 bit, `0..3`):**
   * `0 = DERATING_NONE` (`100%`) · `1 = DERATING_50_PCT` (`50%`) · `2 = DERATING_30_PCT` (`30%`, multi-guasto `REQ-OPZ-05`) · `3 = DERATING_STOP` (`0%`)
3. **`ManeuverCmd_t` (4 bit, `0..15`):**
   * `0 = CMD_STOP` · `1 = CMD_DRIVE_MANUAL` · `2 = CMD_BRAKE_SMOOTH` · `3 = CMD_BRAKE_EMERGENCY`
   * `4 = CMD_EVADE_LEFT` · `5 = CMD_EVADE_RIGHT` · `6 = CMD_ROTATE_ESCAPE_L` · `7 = CMD_ROTATE_ESCAPE_R`
   * `8 = CMD_REVERSE_EVADE` *(ToF < 15 cm)* · `9 = CMD_BRAKE_DOWNHILL` *(Pitch < -20°)*
4. **`StopReason_t` (8 bit — motivo di arresto d'emergenza o sicuro):**
   * `0 = STOP_NONE` · `1 = STOP_USER_BUTTON` · `2 = STOP_OBSTACLE_SONAR` *(attiva reversibile)* · `3 = STOP_TOF_CLIFF` *(attiva reversibile)* · `4 = STOP_IMU_PITCH_UP` *(attiva reversibile)*
   * `5 = STOP_THERMAL_CRIT` · `6 = STOP_ACTUATOR_FAULT` · `7 = STOP_ODOM_FAULT` · `8 = STOP_IMU_FAULT` · `9 = STOP_MOTOR_STALL` · `10 = STOP_REMOTE_LOST` *(arresto sicuro controllato)* · `11 = STOP_COMM_LOST`
5. **`ThermalState_t` (2 bit):** `0 = THERMAL_OK` · `1 = THERMAL_WARN` · `2 = THERMAL_CRIT`.

### 3.2 Bitmask di Stato e Guasto (bit per bit)

* **`G0_StatusMask` (8 bit, prodotta da `STM32G071`):**
  * `b0`: `mot_L_fault` · `b1`: `mot_R_fault` · `b2`: `enc_L_fault` · `b3`: `enc_R_fault` · `b4`: `imu_fault` · `b5`: `motor_stall` · `b6`: `uart_timeout_stop` · `b7`: `motors_enabled`
* **`Sup_FaultMask` (8 bit, prodotta da `H7` e `G4` nel Consenso):**
  * `b0`: `partner_lost` · `b1`: `g0_esp_lost` · `b2`: `joy_lost` · `b3`: `sonar_fault` · `b4`: `tof_or_mag_fault` · `b5`: `thermal_alert` · `b6`: `battery_low` · `b7`: `critical_fault`

### 3.3 Partizionamento Stato Globale (Single-Owner per Variabile)

* **Owner `NODE_G4 (2)`:** Joystick (`joy_x`, `joy_y`, `joy_flags`), 3× Sonar (`sonar_front/left/right_cm`, `sonar_valid_mask`, `sonar_last_id`), Termico/Diag (`temp_g4`, `thermal_state`, `can_err_cnt`), Consenso `G4` (+ Attuazione `G4` solo se master in Degradata).
* **Owner `NODE_H7 (1)`:** Percezione (`heading`, `tof_front/left/right_cm`, `perc_flags`), Consenso `H7`, Attuazione `H7` (`v_ref`, `w_ref`, `sys_mode`, `derating_lvl`, `maneuver_cmd`, `act_flags`).
* **Owner `NODE_G0 (4)` *(via `ESP32`)*:** Odometria velocità (`v_L_meas`, `v_R_meas`, `g0_status_mask`, `vbat`), IMU (`pitch`, `roll`, `yaw_rate`), Posa odometrica (`pos_x`, `pos_y`, `theta`).
* **Owner `NODE_ESP32 (3)`:** Diagnostica gateway (`uart_link_ok`, `g0_alive`, `active_master_node`, `uart_err_cnt`, `can_err_cnt`).

---

## 4. Catalogo Completo dei Frame CAN (1:1 con `minirover.dbc`)

Ogni frame include negli ultimi 2 byte **`seq_cnt` (`uint8_t`, heartbeat ciclico)** e **`crc8` (`uint8_t`, polinomio `0x07`, init `0x00`, su tutti i byte precedenti)**.

### 4.1 Tabella Master dei 14 Frame CAN

| Prio | Hex | Dec (`BO_`) | Nome Messaggio | DLC | Tx (`BU_`) | Rx | Periodo |
| :-: | :---: | :---: | :--- | :-: | :---: | :--- | :---: |
| **0** | `0x009` | **`9`** | `CAN_H7_ESTOP` | 4 | `H7` | `G4,ESP32` | Sporadico (`0`) |
| **0** | `0x00A` | **`10`** | `CAN_G4_ESTOP` | 4 | `G4` | `H7,ESP32` | Sporadico (`0`) |
| **1** | `0x109` | **`265`** | `CAN_H7_CONSENSUS` | 8 | `H7` | `G4` | `20 ms` |
| **1** | `0x10A` | **`266`** | `CAN_G4_CONSENSUS` | 8 | `G4` | `H7` | `20 ms` |
| **2** | `0x209` | **`521`** | `CAN_H7_ACTUATION_CMD` | 8 | `H7` | `ESP32,G4` | `20 ms` |
| **2** | `0x20A` | **`522`** | `CAN_G4_ACTUATION_CMD` | 8 | `G4` | `ESP32,H7` | `20 ms` *(se G4 master)* |
| **3** | `0x30C` | **`780`** | `CAN_G0_ODOM` | 8 | `ESP32` | `H7,G4` | `20 ms` |
| **3** | `0x314` | **`788`** | `CAN_G0_IMU` | 8 | `ESP32` | `H7,G4` | `40 ms` |
| **3** | `0x31C` | **`796`** | `CAN_G0_POSE` | 8 | `ESP32` | `H7,G4` | `40 ms` |
| **4** | `0x40A` | **`1034`** | `CAN_G4_JOYSTICK` | 7 | `G4` | `H7` | `20 ms` |
| **4** | `0x412` | **`1042`** | `CAN_G4_SONARS` | 8 | `G4` | `H7` | `30 ms` *(1 ping TDM)* |
| **4** | `0x419` | **`1049`** | `CAN_H7_PERCEPTION` | 8 | `H7` | `G4` | `50 ms` |
| **5** | `0x50A` | **`1290`** | `CAN_G4_DIAG` | 6 | `G4` | `H7` | `200 ms` |
| **5** | `0x513` | **`1299`** | `CAN_ESP32_DIAG` | 6 | `ESP32` | `H7,G4` | `200 ms` |

### 4.2 Layout Bit-per-Bit dei Payload (Little-Endian)

1. **`0x009` `CAN_H7_ESTOP` / `0x00A` `CAN_G4_ESTOP` (4 B):**
   * `0|8@1+` `stop_reason` · `8|8@1+` `estop_flags` (`b0=hard_lock`) · `16|8@1+` `seq_cnt` · `24|8@1+` `crc8`
2. **`0x109` `CAN_H7_CONSENSUS` / `0x10A` `CAN_G4_CONSENSUS` (8 B):**
   * `0|2@1+` `sys_mode` · `2|2@1+` `derating_lvl` · `4|4@1+` `maneuver_cmd` · `8|16@1-` `v_prop` (`0.001 m/s`) · `24|16@1-` `w_prop` (`0.001 rad/s`) · `40|8@1+` `fault_mask` · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
3. **`0x209` `CAN_H7_ACTUATION_CMD` / `0x20A` `CAN_G4_ACTUATION_CMD` (8 B):**
   * `0|2@1+` `sys_mode` · `2|2@1+` `derating_lvl` · `4|4@1+` `maneuver_cmd` · `8|16@1-` `v_ref` (`0.001 m/s`) · `24|16@1-` `w_ref` (`0.001 rad/s`) · `40|8@1+` `act_flags` (`b0=enable_motors, b1=smooth_brake, b2=reset_odom, b3=rev_direct_rsv`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
4. **`0x30C` `CAN_G0_ODOM` (8 B):**
   * `0|16@1-` `v_L_meas` (`0.001 m/s`) · `16|16@1-` `v_R_meas` (`0.001 m/s`) · `32|8@1+` `g0_status_mask` · `40|8@1+` `vbat` (`0.1 V`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
5. **`0x314` `CAN_G0_IMU` (8 B):**
   * `0|16@1-` `pitch` (`0.01 deg`) · `16|16@1-` `roll` (`0.01 deg`) · `32|16@1-` `yaw_rate` (`0.001 rad/s`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
6. **`0x31C` `CAN_G0_POSE` (8 B):**
   * `0|16@1-` `pos_x` (`0.001 m`, ±32.7 m) · `16|16@1-` `pos_y` (`0.001 m`, ±32.7 m) · `32|16@1-` `theta` (`0.01 deg`, ±180°) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
7. **`0x40A` `CAN_G4_JOYSTICK` (7 B):**
   * `0|16@1-` `joy_x` (`-1000..1000`, `0.1 %`) · `16|16@1-` `joy_y` (`-1000..1000`, `0.1 %`) · `32|8@1+` `joy_flags` (`b0=btn_estop, b1=btn_aux, b2=rev_unlock_rsv, b7=joy_valid`) · `40|8@1+` `seq_cnt` · `48|8@1+` `crc8`
8. **`0x412` `CAN_G4_SONARS` (8 B):**
   * `0|12@1+` `sonar_front_cm` · `12|12@1+` `sonar_left_cm` · `24|12@1+` `sonar_right_cm` (`4095=no_echo`, `4094=fault`) · `36|3@1+` `sonar_valid_mask` (`b0=L, b1=F, b2=R`) · `39|2@1+` `sonar_last_id` (`0=L, 1=F, 2=R`) · `41|7` rsv · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
9. **`0x419` `CAN_H7_PERCEPTION` (8 B):**
   * `0|16@1+` `heading` (`0.01 deg`, `0..359.99°`) · `16|8@1+` `tof_front_cm` · `24|8@1+` `tof_left_cm` · `32|8@1+` `tof_right_cm` · `40|8@1+` `perc_flags` (`b0=cliff, b1=tof_ok, b2=mag_ok, b3=sd_ok, b4=vbat_low_h7`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
10. **`0x50A` `CAN_G4_DIAG` (6 B):**
    * `0|16@1-` `temp_g4` (`0.01 degC`) · `16|8@1+` `thermal_state` · `24|8@1+` `can_err_cnt` · `32|8@1+` `seq_cnt` · `40|8@1+` `crc8`
11. **`0x513` `CAN_ESP32_DIAG` (6 B):**
    * `0|1@1+` `uart_link_ok` · `1|1@1+` `g0_alive` · `2|3@1+` `active_master_node` · `5|3` rsv · `8|8@1+` `uart_err_cnt` · `16|8@1+` `can_err_cnt` · `24|8` rsv · `32|8@1+` `seq_cnt` · `40|8@1+` `crc8`

### 4.3 Verifica Analitica Bus Load (250 kbps, worst-case bit-stuffing)

$$B_{tot} = 4 \cdot (50 \cdot 135) + 2 \cdot (25 \cdot 135) + (50 \cdot 125) + (33.33 \cdot 135) + (20 \cdot 135) + 2 \cdot (5 \cdot 115) = 48{,}350\text{ bps}$$

$$U_{\text{CAN}} = \frac{48{,}350}{250{,}000} = \mathbf{19.34\%} \ll 40\%$$

---

## 5. Protocollo UART (`ESP32 ↔ STM32G0`) & Regole del Gateway `ESP32`

* **Fisico:** `115200 bps`, `8N1`, full-duplex, **3.3 V diretti** (`TX↔RX`, `RX↔TX`, `GND`). Lato `G0`: ricezione tramite **DMA + Idle Line Interrupt** (`T_G0_UART_Rx`).
* **Framing Binario Trasparente (max 14 byte ≈ `1.22 ms`; carico UART ~6.1% TX / ~12.2% RX):**

```text
+------+------+-------------+-----+--------------------+----------+
| 0xAA | 0x55 | CAN_ID (2B) | LEN | PAYLOAD (0..8 B)   | CRC8_U   |
+------+------+-------------+-----+--------------------+----------+
  SOF0   SOF1    uint16 LE    u8    identico al .dbc     u8 (su CAN_ID..PAYLOAD)
```

* **Le 4 Regole del Gateway `ESP32`:**
  1. **ESTOP senza filtri:** qualsiasi `0x009` o `0x00A` con `CRC-8` valido viene inoltrato subito a `G0`.
  2. **Failover Master:** di default inoltra solo `0x209` (`NODE_H7`). Se `0x209` manca per `> 100 ms` e arriva `0x20A` valido (`NODE_G4`), commuta `active_master_node = NODE_G4` e inoltra `0x20A`. Se entrambi mancano `> 100 ms` → `active_master_node = NODE_NONE` + invio `ESTOP` (`STOP_COMM_LOST`) a `G0`.
  3. **Telemetria `G0 → CAN`:** ogni pacchetto UART valido (`0x30C`, `0x314`, `0x31C`) resetta `g0_alive` (`100 ms`) e viene pubblicato su `TWAI`.
  4. **Diagnostica propria (`0x513`, `200 ms`):** permette a `H7`/`G4` di distinguere guasto `G0` da guasto `ESP32`.
* **Watchdog Fail-Safe autonomo su `G0`:** assenza di `0x209`/`0x20A` validi per **`> 100 ms`** → taglio PWM autonomo (`Safe Stop`) + bit `uart_timeout_stop = 1`.

---

## 6. Consenso Distribuito `H7–G4`, Diversità & Matrice FDIR

### 6.1 Diversità di Livello 2 (`REQ-OBB-15`) & Regole di Consenso (`20 ms`)
* **Diversità:** `H7` e `G4` eseguono **due modelli MATLAB/Stateflow distinti progettati indipendentemente** (da membri diversi del team e con struttura/gerarchia indipendente), oltre alla diversità hardware (`STM32H725 + SPI MCP2515` vs `STM32G474RE + FDCAN`).
* **Veto Sicurezza:** se una board non isolata dichiara `SYS_MODE_EMERGENCY`, vince l'arresto; il derating applicato è `max(h7_derating, g4_derating)`.
* **Disaccordo con priorità `H7`:** disaccordo se differisce `maneuver_cmd`, oppure `abs(v_H7 - v_G4) > 50 mm/s` o `abs(w_H7 - w_G4) > 200 mrad/s`. `H7` prevale e logga su SD; dopo **`10` cicli consecutivi (`200 ms`)** di disaccordo persistente, `H7` isola `G4` e commuta in Modalità Degradata.
* **Isolamento su timeout Heartbeat (`> 100 ms`):**
  * **Caduta `H7`:** `G4` isola `H7`, entra in Degradata (`50%`, arresto diretto su ostacoli) ed emette `0x20A` → rover ancora guidabile da joystick al `50%`.
  * **Caduta `G4`:** `H7` isola `G4` ed entra in Degradata (`50%`). Poiché **Joystick e Sonar sono cablati su `G4`**, la perdita di `G4` comporta `joy_valid = 0`: `H7` limita la velocità e arresta in sicurezza il rover protetto da ToF/IMU.

### 6.2 Matrice FDIR a 3 Categorie (9 Guasti + `REQ-OPZ-05`)

* **Categoria A — Sicurezza Attiva Reversibile *(non è un guasto hardware)*:**
  * Sonar `< 70 cm` (`REQ-OBB-11`) / `< 75 cm` (`REQ-OBB-14`), ToF `< 15 cm` / `STOP_TOF_CLIFF` (`> 25 cm`), IMU `Pitch > +20°` (arresto) / `< -20°` (frenata dinamica) → arresto/frenata immediata, ma consentita manovra di svincolo/ripresa appena libero.

* **Categoria B — Guasti Critici → Safe Stop Immediato (`SYS_MODE_EMERGENCY`, `DERATING_STOP = 0%`):**

| Fault # | Malfunzionamento | Condizione di Rilevazione | Azione |
| :-: | :--- | :--- | :--- |
| **2** | Failure doppia board (`H7` + `G4`) | Timeout `0x209` & `0x20A` `> 100 ms` su `ESP32` + watchdog `G0` | `G0` taglia PWM autonomamente |
| **3** | Failure singolo attuatore (`G0`) | `mot_L_fault` o `mot_R_fault` (`PA15_EN_FAULT` / canale fermo) | Safe Stop + log SD |
| **4** | Failure doppio attuatore (`G0`) | Entrambi i canali non rispondono | Safe Stop + disabilitazione `STBY_RESET` |
| **5** | Failure odometria (encoder) | `enc_L_fault` o `enc_R_fault` (incoerenza PWM/encoder/`yaw_rate`) | Safe Stop immediato |
| **8** | Stallo / Avaria motori | `abs(v_ref) > 50 mm/s` e `abs(v_meas) < 10 mm/s` per `> 300 ms` | `G0` taglia PWM + `motor_stall = 1` → Safe Stop |
| **9 (Crit)** | Allarme Termico Critico (`G4`) | `T_G4 >= 60 °C` continui per `>= 3.0 s` (`15` cicli) | `0x00A` (`STOP_THERMAL_CRIT`) → Safe Stop |

* **Categoria C — Guasti Non Critici / Degradabili & Regola `REQ-OPZ-05`:**
  * **Fault 1:** Failure singola board (`H7` o `G4`) → Degradata **`50%`**.
  * **Fault 6:** Failure IMU (`imu_fault = 1`) → **Non Critico degradabile al `50%`** (marcia lenta su terreno piano con odometria encoder, magnetometro, sonar e ToF attivi).
  * **Fault 7:** Perdita controllo remoto (`joy_valid == 0` o timeout `0x40A > 100 ms`) → **Arresto sicuro controllato (`CMD_BRAKE_SMOOTH` → `Motori Fermi`)** finché non torna valido a `0%`.
  * **Fault 9 (Warn) & Batteria bassa (`REQ-OBB-18`):** `T_G4 >= 50 °C` o `V_bat < V_bat_low` → Degradata **`50%`**.
  * **Guasto parziale percezione:** perdita ToF (con sonar attivi) oppure perdita di 1 singolo sonar laterale → Degradata **`50%`**.
  * **Regola Combinatoria `REQ-OPZ-05`:**
    * `0` guasti non critici → **`DERATING_NONE` (`100%`)**
    * `1` guasto non critico → **`DERATING_50_PCT` (`50%`)** + arresto diretto su ostacoli
    * **`>= 2` guasti non critici compatibili** *(es. `H7` persa + `T_warn`, o `IMU` guasta + `ToF` guasto)* → **`DERATING_30_PCT` (`30%`)** + arresto diretto su ostacoli
    * **Combinazione incompatibile** *(es. perdita sia sonar che ToF)* → **`DERATING_STOP` (`0%`, Safe Stop)**

---

## 7. Task Set FreeRTOS Unificato (RTSA & EDC — Periodi Strettamente Distinti)

Politica: **Priority-based Preemptive (Rate/Deadline Monotonic)**, `configTICK_RATE_HZ = 1000`, `osDelayUntil` per tutti i periodici, `#ifdef RTSA_STUB_MODE` per consegna stub RTSA. **Nessuna MCU ha due task periodici con lo stesso periodo.**

### 7.1 `STM32G071` *(Periodi: `10`, `20`, `40 ms` — 100% Armonici → Bound RM = 100%)*

| Task | Tipo | $T_i$ | $D_i$ | Priorità | Funzione / Algoritmi EDC |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_G0_Emergency` | Sporadico | — | 5 ms | Max | `0x009/0x00A`, watchdog UART `> 100 ms`, `Pitch > +20°`, `PA15_EN_FAULT`, stallo |
| `T_G0_UART_Rx` | Sporadico | *(~20 ms)* | 10 ms | Alta | ISR DMA-Idle UART, verifica `CRC8_U`, aggiorna setpoint e watchdog |
| `T_G0_MotorPID` | Periodico | **10 ms** | 10 ms | Media-Alta | Encoder `TIM2/3`, **Uniciclo**, **2× PID `Ts=10ms` Anti-Windup**, **Rampa Smooth**, **Odometria Midpoint**, stallo, PWM `TIM1/16` |
| `T_G0_UART_Tx` | Periodico | **20 ms** | 20 ms | Media | Invia `0x30C` ogni `20 ms`; `0x314` (`G0_IMU`) e `0x31C` (`G0_POSE`) ogni 2 cicli (`40 ms`) |
| `T_G0_IMU` | Periodico | **40 ms** | 40 ms | Bassa | Legge IMU `I2C2`, calcola **`Pitch`/`Roll`** + `yaw_rate`, check soglie **`±20°`** |

### 7.2 `STM32G474RE` *(Periodi: `20`, `30`, `200 ms` — Tutti Distinti)*

| Task | Tipo | $T_i$ | $D_i$ | Priorità CMSIS-V2 | Funzione |
| :--- | :--- | :---: | :---: | :--- | :--- |
| `T_G4_Emergency` | Sporadico | — | 10 ms | `osPriorityRealtime` | E-Stop pulsante, `0x009`, `< 70 cm`, termico critico `3.0 s` → invia **`0x00A`** |
| `T_G4_CAN_Rx` | Sporadico | *(ISR)* | 10 ms | `osPriorityHigh` | ISR `FDCAN1` (NVIC prio `5`), verifica `CRC-8`/`seq_cnt`, aggiorna Stato Globale & heartbeat |
| `T_G4_Joy_Superv` | Periodico | **20 ms** | 20 ms | `osPriorityAboveNormal` | Joystick (`0x40A`) + **`G4_Supervisore_step()` (Stateflow G4)** → `0x10A` (+ `0x20A` se master) |
| `T_G4_Sonar_TDM` | Periodico | **30 ms** | 30 ms | `osPriorityNormal` | 1 ping `HC-SR04`/ciclo (`L→F→R`, 90 ms) via `TIM1`, finestra `150–3000 ms`, `< 70 cm` → `0x412` |
| `T_G4_Temp_Health` | Periodico | **200 ms** | 200 ms | `osPriorityBelowNormal` | Temp interna `ADC1`, timer `3.0 s` critico → **`0x50A`** |

### 7.3 `STM32H725` *(Periodi: `20`, `50`, `100`, `200 ms` — Tutti Distinti)*

| Task | Tipo | $T_i$ | $D_i$ | Priorità | Funzione / Algoritmi EDC |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `T_H7_Emergency` | Sporadico | — | 10 ms | Max | Invia **`0x009`**, forza stop `0x209`, sospende `T_H7_SDLog` dopo flush evento |
| `T_H7_CAN_Rx` | Sporadico | *(ISR)* | 10 ms | Alta | ISR `INT` di `HW-184` (`MCP2515` SPI), verifica `CRC-8`/`seq_cnt`, aggiorna Stato Globale |
| `T_H7_Supervisor` | Periodico | **20 ms** | 20 ms | Media-Alta | **`H7_Supervisore_step()` (Stateflow H7)** + **Heading PID (`MotionEC`)** + consenso → `0x109`, `0x209` |
| `T_H7_ToF_Mag` | Periodico | **50 ms** | 50 ms | Media | `VL53L8CX` 8×8 (**3 zone + FSM 15 cm + Cliff 25 cm**) + `LIS2MDL` → **`0x419`** |
| `T_H7_Health` | Periodico | **100 ms** | 100 ms | Medio-Bassa | Heartbeat `G4`/`G0`/`ESP32`, `VBAT`, transizioni di modalità e disaccordo consenso |
| `T_H7_SDLog` | Periodico | **200 ms** | 200 ms | Min | Logging CSV su scheda SD (`REQ-OPZ-01`), sospendibile in `Emergency` |
