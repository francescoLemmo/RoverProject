# Interface Control Document (ICD) — Mini Rover ad Alta Affidabilità
**Versione:** 5.0 *(evolve la V3.0: controllo remoto spostato su gamepad **8BitDo Bluetooth LE** gestito da **`ESP32-S3-N16R8`**, frame `0x40B`, architettura dual-core ESP32, pinout hardware verificato a banco)*  
**Ambito:** Specifica unica di riferimento per **RTSA**, **EDC**, **AES** e per il database `minirover.dbc`.

> [!NOTE]
> **Evoluzione in V5.0.** Rispetto alla V3.0, il controllo remoto passa da joystick analogico cablato su `G4` a **controller 8BitDo connesso via Bluetooth Low Energy (BLE HID) all'`ESP32-S3-N16R8`** (`0x40B CAN_ESP32_JOYSTICK`, ricevuto sia da `H7` sia da `G4`). Questo semplifica la `G4` (niente ADC/pulsanti esterni), sfrutta i due core dell'`ESP32-S3` (Core 0 per BLE/diagnostica, Core 1 per il bridge real-time `CAN ↔ UART2`) e rende il sistema **simmetricamente *fail-operational*** sia su caduta `H7` sia su caduta `G4`. Le differenze complete rispetto a V3.0 sono elencate in §9; i punti ancora aperti in §10.

---

## 1. Nodi, Architettura Hardware e Schema ID CAN

### 1.1 Tabella Univoca dei `Node ID` (3 bit)

> `0` è riservato a `NODE_NONE`, così un buffer azzerato non viene mai interpretato come nodo valido. `NODE_H7 (1) < NODE_G4 (2)` riflette la priorità decisionale di `H7` anche nell'arbitraggio CAN.

| `Node ID` | Nome Simbolico | Scheda / Ruolo | Sul CAN fisico? |
| :-: | :--- | :--- | :-: |
| **`0`** | `NODE_NONE` | Riservato / Invalido | — |
| **`1`** | `NODE_H7` | Supervisore Primario (`STM32H725IGT6`, `STEVAL-ROBKIT1-1`) | Sì (`SPI5` → `HW-184`) |
| **`2`** | `NODE_G4` | Supervisore Secondario (`NUCLEO-G474RE`) | Sì (`FDCAN1` → `WCMCU-2551`) |
| **`3`** | `NODE_ESP32` | Gateway `CAN ↔ UART` + Host BLE (`ESP32-S3-N16R8`) | Sì (`TWAI` → `WCMCU-2551`) |
| **`4`** | `NODE_G0` | Attuazione Motori (`STM32G071CBT6`, `STEVAL-ROBKIT1-2`) | No *(dietro `ESP32` via UART)* |
| `7` | `NODE_BROADCAST` | Destinazione broadcast logica *(opzionale)* | — |

*Convenzione sorgente:* quando `ESP32` inoltra telemetria prodotta da `G0` usa `SRC_NODE = 4`; per il controllo remoto 8BitDo (`0x40B`) e per la propria diagnostica (`0x513`) usa `SRC_NODE = 3`.

### 1.2 Mappatura Reale di Sensori e Interfacce

*(Verificata sui file `.ioc`, sui sorgenti BSP di `STSW-ROBKIT1-1` / `STSW-ROBKIT1-2` e sui test a banco `G4 ↔ ESP32-S3`.)*

| Nodo | Interfaccia CAN / Seriale / Wireless | Sensori e Risorse Locali |
| :--- | :--- | :--- |
| **H7** | `SPI5` (header `GPIO40`) → modulo `HW-184` (`MCP2515` + `TJA1050`, quarzo **8.000 MHz**) | ToF `VL53L8CX` (`SPI3`, max **15 Hz** in 8×8, tilt 21°), magnetometro `LIS2MDL` (`I2C1`), **IMU `LSM6DSV16BX` (`I2C1`)**, **partitore batteria `VBAT` (`PF5` / `ADC3_INP4`, `×2.6`)**, NOR Flash `W25Q128JV` *(nessuno slot MicroSD on-board)* |
| **G4** | `FDCAN1` (`PA11/PA12`, Classic CAN) → modulo `WCMCU-2551` (`MCP2551`) | 3× sonar `HC-SR04` (5 V, `TIM1` Input Capture), temperatura **interna su `ADC1`** |
| **ESP32-S3** | `TWAI` (`GPIO4/GPIO5`) → `WCMCU-2551` + `UART2` (`GPIO17/GPIO16`) → `G0` + **Bluetooth 5.0 LE (BLE)** | **Host BLE HID per gamepad 8BitDo** *(solo BLE, no Bluetooth Classic BR/EDR; GPIO 3.3 V NON 5V-tolerant)* |
| **G0** | `USART2` (`PA2` TX, `PA3` RX) ↔ `ESP32-S3` | Driver `STSPIN240` (`TIM1_CH1` DX, `TIM16_CH1` SX, fault `PA15_EN_FAULT` **condiviso** fra i due canali), 2× encoder (`TIM2` DX, `TIM3` SX), **IMU `LSM6DSR` (`I2C2`)** — ***nessun ADC configurato: `G0` non misura la batteria*** |

*(La `COM Interface` diretta opzionale `H7 ↔ G4` NON viene implementata: tutto lo scambio avviene su CAN.)*

### 1.3 Architettura degli ID CAN a 11 bit

```text
Bit:  10  9  8  |  7  6  5  4  3  |  2  1  0
     +----------+-----------------+----------+
     | PRIORITY |    MSG_TYPE     | SRC_NODE |
     |  (3 bit) |     (5 bit)     |  (3 bit) |
     +----------+-----------------+----------+
```

$$\text{CAN\_ID} = (\text{PRIORITY} \ll 8) \mid (\text{MSG\_TYPE} \ll 3) \mid \text{SRC\_NODE}$$

* **Classi `PRIORITY`** (valore più basso = priorità più alta): `0` Emergency Stop · `1` Consenso `H7 ↔ G4` · `2` Comandi Attuazione · `3` Telemetria `G0` e IMU · `4` Input Utente e Percezione · `5` Diagnostica.
* `MSG_TYPE` è un progressivo **locale alla classe** (non ha significato globale).
* `SRC_NODE = CAN_ID & 0x07`: nessuna collisione possibile fra trasmettitori diversi, filtri hardware immediati per classe o per nodo.

### 1.4 Parametri Fisici CAN e Bit-Timing

Classic CAN 2.0A (ID 11 bit, max 8 byte), **`250 kbps`**, **Sample Point `75.0%`**, `16 TQ/bit` (`TQ = 250 ns`), `SJW = 1`, payload Little-Endian.

* **`MCP2515` (`8 MHz`):** `BRP = 0` (`TQ = 250 ns`, 16 TQ/bit), `Sync=1, Prop=5, PS1=6, PS2=4` → `CNF1 = 0x00`, `CNF2 = 0xAC`, `CNF3 = 0x03`.
* **`FDCAN1` su `G4` *(verificato a banco)*:** `FDCAN_FRAME_CLASSIC`, `Prescaler = 6`, `Seg1 = 11`, `Seg2 = 4`, `SJW = 1` con clock kernel `PCLK1 = HSE = 24 MHz`.
* **`TWAI` su `ESP32-S3` *(verificato a banco con `G4`)*:** `quanta_resolution_hz = 4 MHz` (ESP-IDF 5/6) oppure `BRP = 20` su APB `80 MHz` (ESP-IDF 4), `tseg_1 = 11`, `tseg_2 = 4`, `sjw = 1`.

### 1.5 Checklist Elettrica e di Pinout (PRIMA dell'accensione)

> [!CAUTION]
> Controllare questi vincoli prima di alimentare le schede: evitano danni ai GPIO (3.3 V vs 5 V), conflitti sul connettore `J1` e giorni di debug su CAN, SPI, UART e BLE.

1. **Adattamento 5 V → 3.3 V sui moduli CAN.** `WCMCU-2551` e `HW-184` richiedono `VCC = 5 V`; le uscite verso le MCU (`RXD`; `MISO` e `INT`) lavorano a **5 V**. **Massa comune fra tutte e 4 le schede.**
   * **`ESP32-S3-N16R8` *(verificato a banco)*:** partitore **obbligatorio `1 kΩ + 2 kΩ`** tra `MCP2551 RXD` e **`GPIO5`** (`TWAI_RX`, ~3.33 V a riposo). **`GPIO4`** (`TWAI_TX`) pilota `TXD` direttamente a 3.3 V. `UART2` verso `G0` su **`GPIO17` (`TX`) / `GPIO16` (`RX`)**. Alimentare `WCMCU-2551` dal pin `5V` della scheda; usare la porta USB-C **`UART`/`COM`** (`GPIO43/44`) per console/upload. *(Su ESP32-S3-N16R8 `GPIO22` non esiste, `GPIO33–37` sono riservati alla PSRAM Octal, `GPIO19–20` alla USB nativa, `GPIO48` al LED RGB e `GPIO0, 3, 45, 46` sono strapping pin.)*
   * **`H7` (`HW-184` su `GPIO40`):** bus `SPI5` = `PJ10` (`MOSI`), `PJ11` (`MISO`), `PK0` (`SCK`), `PD10` (`CS`). Nel progetto ST `MX_SPI5_Init()` imposta `SPI_DATASIZE_4BIT` a `68.75 MHz`: riconfigurare a **`SPI_DATASIZE_8BIT`**, `CPOL=0, CPHA=0`, prescaler `/32` (**~4.3 MHz** < 10 MHz del `MCP2515`). Per `INT` usare una EXTI libera (`EXTI4, 5, 7, 12` sono occupate): es. **`PE3`**, **`PE10`** o **`PB1`**. Level shifter o partitore su `MISO` e `INT`.
   * **`G4` (`WCMCU-2551`) *(verificato a banco)*:** `FDCAN1` configurato su **`PA11` (`RX`, `CN10 Pin 14`) / `PA12` (`TX`, `CN10 Pin 12`)** (`FT_u`, 5V-tolerant con `GPIO_NOPULL`, nessuna interferenza con `PB8-BOOT0`). Alimentare il `WCMCU-2551` dal `5V` della Nucleo stessa così si accendono e spengono insieme.
2. **Isolamento del connettore `J1` (`H7 ↔ G0`).** Sul flat a 12 pin passano alimentazione, seriale `H7 UART4 (PA0/PA1) ↔ G0 USART2 (PA2/PA3)` e il reset **`PE15_MTR_BRD_GPIO_RST`**. Con `ESP32-S3` interposto su `USART2`: (a) su `H7` disabilitare `UART4` (`PA0/PA1` in High-Z) e mettere **`PE15` in Input/High-Z**, così un guasto di `H7` non resetta mai `G0`; (b) su `G0` **eliminare ogni `printf` / `TRACE_I` su `USART2`** (`__io_putchar` scrive su `huart2` e corromperebbe i pacchetti binari): redirigere il debug su `USART1` (`PB6/PB7`).
3. **Terminazione CAN:** **`60 Ω`** tra `CANH` e `CANL` a schede spente (due `120 Ω` alle sole estremità del bus).
4. **Sonar `HC-SR04`:** alimentazione 5 V; `ECHO` (5 V) su pin `FT` di `G4` (`PA8/PA9/PA10`, Input Capture `TIM1`, `GPIO_NOPULL`) o tramite partitore `1 kΩ / 2 kΩ`. Campionamento in **TDM**, un sensore ogni **30 ms** (`Left → Front → Right`, ciclo **90 ms**) per evitare crosstalk acustico.
5. **Controller Bluetooth 8BitDo (`ESP32-S3`):** l'`ESP32-S3` integra **solo Bluetooth 5.0 LE (BLE)** e non Bluetooth Classic (BR/EDR). Il controller 8BitDo deve quindi operare in una **modalità BLE HID** (profilo `HOGP`, UUID servizio `0x1812`), gestita da `ESP32-S3` tramite libreria BLE Client (`NimBLE-Arduino` o `Bluepad32 BLE`) eseguita esclusivamente su **Core 0**. Nessun pin GPIO aggiuntivo richiesto.
6. **Batteria e temperatura:** `VBAT` è cablato su **`H7`** (`PF5` → `ADC3_INP4`, `VOLT_FACTOR = 2.6`, `BSP_Battery_State()` in `bsp_misc.c`): portare `ADC3` a 12 bit con sampling time lungo. Temperatura interna su **`G4`** via `ADC1` (`__LL_ADC_CALC_TEMPERATURE`, `T_idle ≈ 25–29 °C` verificata a banco).
7. **Logging (`REQ-OPZ-01`):** la scheda `H7` non ha slot MicroSD. Un lettore SPI esterno va su un bus **distinto** da quello del `MCP2515` (una scrittura SD da 5–20 ms bloccherebbe la ricezione CAN); in alternativa bufferizzare in RAM / NOR Flash e riversare fuori dai cicli critici.

### 1.6 Parametri Meccanici (`STSW-ROBKIT1-2`, `encoder.h`)

Raggio ruota `r = 3.25 cm` · Carreggiata `L = 11.5 cm` · Encoder `1060` tick/giro · `PWM_MAX = 49959` · deadzone motori sotto ~20% PWM.

---

## 2. Decisioni Progettuali (`[A SCELTA]` e `[DA DEFINIRE]`)

Questi valori vanno riportati identici nelle tre relazioni. Le voci **(P)** sono provvisorie (§10).

| Requisito | Voce | Valore | Motivazione |
| :--- | :--- | :--- | :--- |
| Cinematica | Limiti nominali **(P)** | `v_max_nom = 0.50 m/s`, `w_max_nom = 3.0 rad/s`, `a_max = 0.80 m/s²` (frenata d'emergenza), `a_smooth = 0.40 m/s²` (rampa `REQ-OPZ-02`) | `0.50 m/s` coincide con il limite già presente nel firmware `G0` (`MAX_LINEAR_SPEED`). Da confermare dopo l'identificazione dei motori (EDC). |
| `REQ-OBB-02/04` | Pulsanti 8BitDo **(P)** | **`BTN1` (Stop di Emergenza):** tasto `B` (o `L1+R1`, da confermare sul modello) · **`BTN2` (Rearm):** tasto `Start`/`+` (uscita da `EMERGENCY`, §6.4) | Arresto immediato accessibile istantaneamente; `Start` evita riarmi accidentali durante la guida. |
| `REQ-OBB-03` | Semantica Joystick 8BitDo | **Opzione A** (proporzionale diretta) su stick analogico sinistro normalizzato in `−1000..+1000`, deadzone **±5%**: `v_ref = joy_y/1000 · v_max`, `w_ref = −joy_x/1000 · w_max` (`w > 0` = antiorario). Disconnessione BLE (`onDisconnect` / Supervision Timeout `≤ 1.0 s`) ⇒ `joy_valid = 0`, `joy_x = joy_y = 0` | Rilascio levetta o caduta link BLE = velocità nulla (*fail-safe* naturale). BLE HID trasmette solo su variazione, quindi la vivezza del link è monitorata dal Link-Layer Supervision Timeout. |
| `REQ-OBB-10` | Ostacolo FERMO frontale | Frenata *smooth* fino a **Motori Fermi** quando `sonar_front < d_brake_front = 150 cm` in avanzamento | Vedi verifica §2.1: arresto a ≥ 1.11 m dall'ostacolo, fuori dalla fascia `< 75 cm`. |
| `REQ-OBB-11` | Ostacolo IMPROVVISO `< 70 cm` | In `NORMAL`: **`CMD_BRAKE_EMERGENCY`**; a rover fermo, **rotazione sul posto `±60°`** verso un lato libero (sonar laterale `≥ 100 cm`), scelto pseudo-casualmente se entrambi liberi; nessun lato libero ⇒ resta fermo. Trigger sul **fronte** (`≥ 70 → < 70 cm`), inibito durante la rotazione di svincolo. | È una **manovra del supervisore, NON un frame `ESTOP`**: un latch impedirebbe la rotazione richiesta dal requisito. |
| `REQ-OBB-12` | Partenza da fermo | Inibisce `v_ref > 0` se `sonar_front < 150 cm` (rilascio a `> 160 cm`) oppure `tof_front < 25 cm`; rotazione sul posto e retromarcia restano consentite | Stessa soglia di `REQ-OBB-10`: nessuna zona in cui il rover riparte per frenare subito. |
| `REQ-OBB-14` | Ostacolo IN MOVIMENTO (`1.5–3.0 m`) | Finestra **`180 ms ≤ Δt ≤ 3000 ms`** fra il primo rilevamento di due sonar diversi (con isteresi `±10 cm` sui bordi di banda). Sterzata **dopo** il 2° sonar: `L→F`, `L→R` ⇒ **Sinistra**; `R→F`, `R→L` ⇒ **Destra**; `F→R` ⇒ **Sinistra**; `F→L` ⇒ **Destra**; mantenuta finché **1° sonar, 2° sonar e frontale** sono tutti `> 3.0 m` (max `1.5 s`). **Override:** qualsiasi sonar `< 75 cm` ⇒ arresto immediato. Solo in `NORMAL`. | Vedi §2.2. |
| `REQ-OBB-17` | Modalità Degradata | **`v_max_deg = 50% · v_max_nom`**, `w_max_deg = 50% · w_max_nom`; arresto completo se un sonar qualsiasi `< 100 cm` (frontale: `< 150 cm`); niente evitamento dinamico né rotazione di svincolo | Dimezzare `v` riduce del **75%** la componente cinetica `v²/2a` dello spazio d'arresto, compensando la perdita di ridondanza. |
| `REQ-OBB-18`, Sez. 4.9 | Soglie Termiche (`G4`) | **Warning:** `T ≥ 50 °C` (rientro a `< 47 °C`) ⇒ Degradata · **Critico:** `T ≥ 60 °C` continui per **`3.0 s`** ⇒ Safe Stop | Calibrate su `T_idle ≈ 25–29 °C` misurata sulla `NUCLEO-G474RE`; lontane dagli 85 °C e riproducibili in laboratorio. `3.0 s` filtra il rumore ADC. |
| `REQ-OBB-18` | Soglie Batteria (`H7`) **(P)** | **Low:** `V_bat < 6.6 V` continui per `2.0 s` (rientro a `> 6.9 V`) ⇒ Degradata · **Critico:** `V_bat < 6.0 V` ⇒ Safe Stop | Valori per pacco 6×AA NiMH; da adattare al pacco reale. |
| `REQ-OBB-19`, EDC | ToF 8×8 e IMU | ToF: 3 zone (`L: 0..1`, `F: 2..5`, `R: 6..7`); righe orizzonte (`0..3`) ⇒ ostacolo vicino **`< 15 cm`** (arresto + inversione + scelta lato); righe suolo (`4..7`) ⇒ **Cliff `> 25 cm`**. IMU: **`Pitch > +20°`** arresto, **`Pitch < −20°`** frenata dinamica. | Fissi da specifiche EDC. Separare righe orizzonte e suolo evita falsi Cliff con sensore inclinato di 21°. |
| Diagnostica | Timeout | Vedi §4.2 (heartbeat **`60 ms`**, watchdog `G0` **`120 ms`**, BLE LL Supervision Timeout **`1.0 s`**). Stallo: `abs(v_ref) > 50 mm/s` e `abs(v_meas) < 10 mm/s` per **`300 ms`** | La gerarchia `60 < 120` garantisce il failover senza buchi di controllo. |
| Opzionali | Scope | **Inclusi:** `REQ-OPZ-01`, `REQ-OPZ-02`, `REQ-OPZ-05`. **Bassa priorità:** `REQ-OPZ-03`, `REQ-OPZ-04` | Bit `rev_unlock_rsv` e `rev_direct_rsv` già riservati nel protocollo. |

### 2.1 Verifica della Soglia `d_brake_front`

Latenza peggiore dalla comparsa dell'ostacolo all'inizio della frenata: ciclo TDM `90 ms` + supervisore `20 ms` + gateway `~2 ms` + PID `10 ms` ≈ `125 ms` → budget **`t_lat = 150 ms`**.

$$d_{stop} = v \cdot t_{lat} + \frac{v^2}{2a}$$

* Frenata *smooth* (`0.50 m/s`, `0.40 m/s²`): `0.075 + 0.3125 ≈ 0.39 m` → arresto a **≥ 1.11 m** dall'ostacolo.
* Frenata d'emergenza da `70 cm` (`0.50 m/s`, `0.80 m/s²`): `0.075 + 0.156 ≈ 0.23 m` → arresto a **≥ 0.47 m**.

### 2.2 Motivazione della Finestra `T_mov`

Con sonar a `±45°` e ostacolo a `d ∈ [1.5, 3.0] m`, la corda fra gli assi di due sonar adiacenti è `s = 2d·sin(22.5°) ∈ [1.15, 2.30] m`, quindi `Δt = s / v_obs`.

* **`T_mov_min = 180 ms`:** con il TDM gli istanti di rilevamento distano `30/60 ms + k·90 ms`. Un ostacolo largo e statico compare su due sonar entro `120 ms`, quindi viene scartato; `180 ms` non coincide con nessun punto della griglia (nessuna ambiguità `<`/`≤`).
* **`T_mov_max = 3000 ms`:** copre `v_obs ≥ 0.38 m/s` a `1.5 m` e `≥ 0.77 m/s` a `3.0 m` (pedone lento); oltre, due rilevamenti si considerano scorrelati.
* **Caso limite `F→R` / `F→L` (`REQ-OBB-14`):** per `L→F`/`L→R` (SX) e `R→F`/`R→L` (DX) si applica letteralmente la regola *"sterza nella direzione del 1° sensore"*. Quando invece il 1° sensore è `Front` (che non definisce una direzione laterale di sterzata), la direzione di svincolo opposta al 2° sensore (`F→R ⇒ Sinistra`, `F→L ⇒ Destra`) consente comunque di passare alle spalle dell'ostacolo in allontanamento.

---

## 3. Stato Globale, `enum` e Bitmask Ufficiali

### 3.1 `enum` (1:1 con `VAL_` in `minirover.dbc`)

1. **`SystemMode_t` (2 bit):** `0 = SYS_MODE_INIT` · `1 = SYS_MODE_NORMAL` · `2 = SYS_MODE_DEGRADED` · `3 = SYS_MODE_EMERGENCY`
2. **`DeratingLevel_t` (2 bit):** `0 = DERATING_NONE` (`100%`) · `1 = DERATING_50_PCT` · `2 = DERATING_30_PCT` *(multi-guasto `REQ-OPZ-05`)* · `3 = DERATING_STOP` (`0%`)
3. **`ManeuverCmd_t` (4 bit):**
   * `0 = CMD_STOP` · `1 = CMD_DRIVE_MANUAL` · `2 = CMD_BRAKE_SMOOTH` · `3 = CMD_BRAKE_EMERGENCY`
   * `4 = CMD_EVADE_LEFT` · `5 = CMD_EVADE_RIGHT` *(evitamento dinamico `REQ-OBB-14`)*
   * `6 = CMD_ROTATE_ESCAPE_L` · `7 = CMD_ROTATE_ESCAPE_R` *(svincolo `REQ-OBB-11`)*
   * `8 = CMD_REVERSE_EVADE` *(ToF `< 15 cm`)* · `9 = CMD_BRAKE_DOWNHILL` *(`Pitch < −20°`)*
4. **`StopReason_t` (8 bit):**
   * `0 = STOP_NONE` · `1 = STOP_USER_BUTTON`
   * `2 = STOP_OBSTACLE_SONAR` · `3 = STOP_TOF_CLIFF` · `4 = STOP_IMU_PITCH_UP` — *Categoria A (§7): **solo per il log**, mai trasmessi in un frame `ESTOP`*
   * `5 = STOP_THERMAL_CRIT` · `6 = STOP_ACTUATOR_FAULT` · `7 = STOP_ODOM_FAULT` · `8 = STOP_DUAL_IMU_FAULT` *(solo guasto contemporaneo di entrambe le IMU `G0 + H7`)* · `9 = STOP_MOTOR_STALL`
   * `10 = STOP_REMOTE_LOST` *(solo log: arresto controllato)* · `11 = STOP_COMM_LOST` · `12 = STOP_BATTERY_CRIT`
5. **`ThermalState_t` (2 bit):** `0 = THERMAL_OK` · `1 = THERMAL_WARN` · `2 = THERMAL_CRIT`

### 3.2 Bitmask

* **`G0_StatusMask` (8 bit):** `b0 mot_L_fault` · `b1 mot_R_fault` · `b2 enc_L_fault` · `b3 enc_R_fault` · `b4 imu_fault` · `b5 motor_stall` · `b6 uart_timeout_stop` · `b7 motors_enabled`
* **`Sup_FaultMask` (8 bit, nel Consenso):** `b0 partner_lost` · `b1 g0_esp_lost` · `b2 joy_lost` · `b3 sonar_fault` · `b4 tof_or_mag_fault` · `b5 thermal_alert` · `b6 battery_low` · `b7 critical_fault`
* **`joy_flags` (in `0x40B`):** `b0 btn_estop` · `b1 btn_rearm` · `b2 rev_unlock_rsv` · `b7 joy_valid` *(1 = 8BitDo connesso BLE e report fresco)*
* **`act_flags`:** `b0 enable_motors` · `b1 smooth_brake` · `b2 reset_odom` · `b3 rev_direct_rsv`
* **`perc_flags`:** `b0 cliff` · `b1 tof_ok` · `b2 mag_ok` · `b3 obs_15cm` · `b4 heading_valid`
* **`h7_diag_flags`:** `b0 vbat_low` · `b1 vbat_crit` · `b2 imu_h7_ok` · `b3 sd_ok`
* **`estop_flags`:** `b0 hard_lock` (`1` = non riarmabile senza power-cycle, §6.4)
* **`esp32_status` (Byte 0 di `0x513`):** `b0 uart_link_ok` · `b1 g0_alive` · `b2..b4 active_master_node` · **`b5 bt_joy_connected`** *(1 = 8BitDo connesso via BLE)* · `b6..b7 rsv`

### 3.3 Partizionamento (un solo Owner per variabile)

| Owner | Variabili | Frame |
| :--- | :--- | :--- |
| **`NODE_G4`** | Sonar (`sonar_front/left/right_cm`, `sonar_valid_mask`, `sonar_last_id`); Termico (`temp_g4`, `thermal_state`, `can_err_cnt`); Consenso `G4`; Attuazione `G4` *(solo se master)* | `0x412`, `0x50A`, `0x10A`, `0x20A` |
| **`NODE_H7`** | Percezione (`heading`, `tof_front/left/right_cm`, `perc_flags`); **IMU `H7` (`pitch_h7`, `roll_h7`, `yaw_rate_h7`)**; **Energia e Diag (`vbat`, `h7_diag_flags`, `can_err_cnt`)**; Consenso `H7`; Attuazione `H7` | `0x311`, `0x419`, `0x519`, `0x109`, `0x209` |
| **`NODE_G0`** *(via `ESP32-S3`)* | Odometria (`v_L_meas`, `v_R_meas`, `g0_status_mask`, `pwm_avg_pct`); IMU (`pitch`, `roll`, `yaw_rate`); Posa (`pos_x`, `pos_y`, `theta`) | `0x30C`, `0x314`, `0x31C` |
| **`NODE_ESP32`** | **Controllo Remoto 8BitDo BLE (`joy_x`, `joy_y`, `joy_flags`)**; Gateway & BLE Diag (`uart_link_ok`, `g0_alive`, `active_master_node`, **`bt_joy_connected`**, `uart_err_cnt`, `can_err_cnt`) | **`0x40B`**, `0x513` |

Lo Stato Globale è replicato localmente su `H7` e `G4`; ogni partizione ricevuta porta un timestamp `last_rx_tick` per il controllo di freschezza.

---

## 4. Protocollo CAN

### 4.1 Tabella Master dei 16 Frame

| Prio  |     Hex     | Dec (`BO_`) | Nome                     |  DLC  |     Tx      | Rx          |                   Periodo                    |
| :---: | :---------: | :---------: | :----------------------- | :---: | :---------: | :---------- | :------------------------------------------: |
| **0** |   `0x009`   |     `9`     | `CAN_H7_ESTOP`           |   4   |    `H7`     | `G4,ESP32`  |      Evento + **`20 ms`** finché attivo      |
| **0** |   `0x00A`   |    `10`     | `CAN_G4_ESTOP`           |   4   |    `G4`     | `H7,ESP32`  |      Evento + **`20 ms`** finché attivo      |
| **1** |   `0x109`   |    `265`    | `CAN_H7_CONSENSUS`       |   8   |    `H7`     | `G4`        |                   `20 ms`                    |
| **1** |   `0x10A`   |    `266`    | `CAN_G4_CONSENSUS`       |   8   |    `G4`     | `H7`        |                   `20 ms`                    |
| **2** |   `0x209`   |    `521`    | `CAN_H7_ACTUATION_CMD`   |   8   |    `H7`     | `ESP32,G4`  |                   `20 ms`                    |
| **2** |   `0x20A`   |    `522`    | `CAN_G4_ACTUATION_CMD`   |   8   |    `G4`     | `ESP32,H7`  |       `20 ms` *(solo se `G4` master)*        |
| **3** |   `0x30C`   |    `780`    | `CAN_G0_ODOM`            |   8   |   `ESP32`   | `H7,G4`     |                   `20 ms`                    |
| **3** |   `0x311`   |    `785`    | `CAN_H7_IMU`             |   8   |    `H7`     | `G4`        |                   `40 ms`                    |
| **3** |   `0x314`   |    `788`    | `CAN_G0_IMU`             |   8   |   `ESP32`   | `H7,G4`     |                   `40 ms`                    |
| **3** |   `0x31C`   |    `796`    | `CAN_G0_POSE`            |   8   |   `ESP32`   | `H7,G4`     |                   `40 ms`                    |
| **4** | **`0x40B`** | **`1035`**  | **`CAN_ESP32_JOYSTICK`** | **7** | **`ESP32`** | **`H7,G4`** | **`20 ms`** *(+ immediato su fronte `BTN1`)* |
| **4** |   `0x412`   |   `1042`    | `CAN_G4_SONARS`          |   8   |    `G4`     | `H7`        |            `30 ms` *(1 ping TDM)*            |
| **4** |   `0x419`   |   `1049`    | `CAN_H7_PERCEPTION`      |   8   |    `H7`     | `G4`        |                   `50 ms`                    |
| **5** |   `0x50A`   |   `1290`    | `CAN_G4_DIAG`            |   6   |    `G4`     | `H7`        |                   `200 ms`                   |
| **5** |   `0x513`   |   `1299`    | `CAN_ESP32_DIAG`         |   6   |   `ESP32`   | `H7,G4`     |                   `200 ms`                   |
| **5** |   `0x519`   |   `1305`    | `CAN_H7_DIAG`            |   6   |    `H7`     | `G4`        |                   `200 ms`                   |

### 4.2 Rilevazione Errori e Timeout (`REQ-OBB-16`)

Ogni frame termina con **`seq_cnt`** e **`crc8`** (ultimi 2 byte).

1. **`seq_cnt` (`uint8_t`, ciclico):** rileva frame persi, duplicati o congelati e funge da heartbeat. Al primo frame valido dopo il boot si inizializza `prev_seq = new_seq`. Successivamente, posto `delta = (uint8_t)(new_seq - prev_seq)`:
   * **`1 ≤ delta ≤ 127`:** frame *fresco* e accettato (se `delta > 1` si registra un contatore di frame persi ma il dato valido aggiorna comunque lo Stato Globale); aggiorna `prev_seq` e `last_rx_tick`.
   * **`delta == 0` o `delta > 127`:** frame duplicato, congelato o fuori ordine → **scartato**, `last_rx_tick` **non** viene aggiornato.
2. **`crc8` (end-to-end):** CRC-8 (`poly = 0x07`, `init = 0x00`, `xorout = 0x00`, no reflect) calcolato su **`[id_lo, id_hi, B0 … B(DLC−2)]`**, dove `id_lo`/`id_hi` sono i due byte del CAN ID (`uint16`, Little-Endian). Includere l'ID intero è necessario: con lo schema di §1.3 `0x009`, `0x109` e `0x209` hanno lo stesso byte basso e coppie come `0x209`/`0x20A` hanno lo stesso layout.
   * **Regola di scarto:** se il `crc8` è errato, il frame è **scartato**, si incrementa `can_err_cnt` e **non** si aggiornano né `prev_seq` né `last_rx_tick` (quindi **3 errori CRC consecutivi** sui frame a `20 ms` fanno scattare naturalmente il timeout `60 ms` di nodo perso).
   * **Responsabilità calcolo `G0_*` (`0x30C`, `0x314`, `0x31C`):** il `crc8` interno dei frame di telemetria `G0` è **calcolato direttamente da `STM32G071`** (e `ESP32-S3` lo inoltra sul CAN **senza mai ricalcolarlo**), garantendo integrità **end-to-end** sul tratto `G0 → UART → ESP32 → CAN → H7/G4` così come avviene in direzione opposta per `0x209`/`0x20A`.
3. **Gerarchia dei timeout (regola generale `3 × T_frame` sui frame periodici):**

| Timeout | Valore | Dove viene valutato | Effetto |
| :--- | :---: | :--- | :--- |
| `T_hb_timeout` (frame `20 ms`: partner, `G0_ODOM`, `0x40B` joystick) | **`60 ms`** (3 cicli) | Nel supervisore a `20 ms` di `H7` e `G4` | Isolamento partner / `g0_esp_lost` / `joy_lost` |
| Timeout partizioni più lente (`30 / 40 / 50 / 200 ms`) | **`3 × T_frame`** (`90 / 120 / 150 / 600 ms`) | Su `H7` e `G4` tramite `last_rx_tick` | Marca la singola partizione scaduta (`sonar_fault`, `imu_fault`, `tof_or_mag_fault`, diag) |
| Supervisione link BLE 8BitDo | **`1.0 s`** *(LL Supervision Timeout + `onDisconnect`)* | Su `ESP32-S3` (Core 0, NimBLE) | Pone `joy_valid = 0`, `joy_x = joy_y = 0` in `0x40B` e `bt_joy_connected = 0` in `0x513` |
| Failover gateway | **`60 ms`** | `ESP32-S3` (Core 1) | Commuta sul comando dell'altro supervisore |
| `T_g0_wdg` (watchdog attuazione) | **`120 ms`** (6 cicli) | `G0` | `PWM = 0` autonomo + `uart_timeout_stop = 1` |

4. **Ripetizione `ESTOP` (`0x009` / `0x00A`):** inviato **immediatamente** all'evento (latenza `< 10 ms`) e **ripetuto ogni `20 ms`** con `seq_cnt` incrementato finché lo stato `SYS_MODE_EMERGENCY` permane attivo, così anche un nodo che si sta riavviando o ha subito un overflow RX riceve sicuramente lo stop.

**Verifica del failover.** Se `H7` cade a `t0` (ultimo frame valido): `G4` rileva il timeout fra `t0 + 60` e `t0 + 80 ms` ed emette `0x20A` nella stessa attivazione; `ESP32-S3` lo inoltra in `~2 ms`; `G0` riceve un comando valido entro `~t0 + 85 ms` **< 120 ms**. Il margine (`≥ 35 ms`) assorbe anche la perdita di un frame `0x20A`.

### 4.3 Layout Bit-per-Bit (notazione DBC `start|len@1±`, Little-Endian)

1. **`0x009` / `0x00A` `ESTOP` (4 B):** `0|8@1+` `stop_reason` · `8|8@1+` `estop_flags` · `16|8@1+` `seq_cnt` · `24|8@1+` `crc8`
2. **`0x109` / `0x10A` `CONSENSUS` (8 B):** `0|2@1+` `sys_mode` · `2|2@1+` `derating_lvl` · `4|4@1+` `maneuver_cmd` · `8|16@1-` `v_prop` (`0.001 m/s`) · `24|16@1-` `w_prop` (`0.001 rad/s`) · `40|8@1+` `fault_mask` · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
3. **`0x209` / `0x20A` `ACTUATION_CMD` (8 B):** `0|2@1+` `sys_mode` · `2|2@1+` `derating_lvl` · `4|4@1+` `maneuver_cmd` · `8|16@1-` `v_ref` (`0.001 m/s`) · `24|16@1-` `w_ref` (`0.001 rad/s`) · `40|8@1+` `act_flags` · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
4. **`0x30C` `G0_ODOM` (8 B):** `0|16@1-` `v_L_meas` (`0.001 m/s`) · `16|16@1-` `v_R_meas` (`0.001 m/s`) · `32|8@1+` `g0_status_mask` · `40|8@1+` `pwm_avg_pct` (`0..100 %`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
5. **`0x311` `CAN_H7_IMU` / `0x314` `CAN_G0_IMU` (8 B):** `0|16@1-` `pitch` (`0.01 deg`) · `16|16@1-` `roll` (`0.01 deg`) · `32|16@1-` `yaw_rate` (`0.001 rad/s`) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
6. **`0x31C` `G0_POSE` (8 B):** `0|16@1-` `pos_x` (`0.001 m`, ±32.7 m) · `16|16@1-` `pos_y` (`0.001 m`, ±32.7 m) · `32|16@1-` `theta` (`0.01 deg`, ±180°) · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`. *Politica overflow:* `pos_x` e `pos_y` **saturano** a `INT16_MIN` / `INT16_MAX` (`−32.768` / `+32.767 m`, **mai wrap-around**; azzerabili con `act_flags.reset_odom = 1`), mentre `theta` wrappa in `[-180.00, +180.00) deg`.
7. **`0x40B` `CAN_ESP32_JOYSTICK` (7 B):** `0|16@1-` `joy_x` (`−1000..1000`) · `16|16@1-` `joy_y` (`−1000..1000`) · `32|8@1+` `joy_flags` (`b0 btn_estop`, `b1 btn_rearm`, `b2 rev_unlock_rsv`, `b7 joy_valid`) · `40|8@1+` `seq_cnt` · `48|8@1+` `crc8`
8. **`0x412` `G4_SONARS` (8 B):** `0|12@1+` `sonar_front_cm` · `12|12@1+` `sonar_left_cm` · `24|12@1+` `sonar_right_cm` (`4095 = no_echo`, `4094 = fault`) · `36|3@1+` `sonar_valid_mask` (`b0=L, b1=F, b2=R`) · `39|2@1+` `sonar_last_id` (`0=L, 1=F, 2=R`) · `41|7` rsv · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
9. **`0x419` `H7_PERCEPTION` (8 B):** `0|16@1+` `heading` (`0.01 deg`, `0..359.99°`) · `16|8@1+` `tof_front_cm` · `24|8@1+` `tof_left_cm` · `32|8@1+` `tof_right_cm` (`255 = fuori portata`) · `40|8@1+` `perc_flags` · `48|8@1+` `seq_cnt` · `56|8@1+` `crc8`
10. **`0x50A` `G4_DIAG` (6 B):** `0|16@1-` `temp_g4` (`0.01 degC`) · `16|8@1+` `thermal_state` · `24|8@1+` `can_err_cnt` · `32|8@1+` `seq_cnt` · `40|8@1+` `crc8`
11. **`0x513` `ESP32_DIAG` (6 B):** `0|1@1+` `uart_link_ok` · `1|1@1+` `g0_alive` · `2|3@1+` `active_master_node` · **`5|1@1+` `bt_joy_connected`** · `6|2` rsv · `8|8@1+` `uart_err_cnt` · `16|8@1+` `can_err_cnt` · `24|8` rsv · `32|8@1+` `seq_cnt` · `40|8@1+` `crc8`
12. **`0x519` `H7_DIAG` (6 B):** `0|8@1+` `vbat` (`0.1 V`) · `8|8@1+` `h7_diag_flags` · `16|8@1+` `can_err_cnt` · `24|8` rsv · `32|8@1+` `seq_cnt` · `40|8@1+` `crc8`

### 4.4 Verifica Analitica del Bus Load (250 kbps, worst-case bit-stuffing)

Frame da 8 B = 135 bit, 7 B = 125 bit, 6 B = 115 bit, 4 B (`ESTOP`) = 95 bit; fra `0x209` e `0x20A` ne è attivo uno solo.

$$B_{tot} = 4 \cdot (50 \cdot 135) + 3 \cdot (25 \cdot 135) + (50 \cdot 125) + (33.33 \cdot 135) + (20 \cdot 135) + 3 \cdot (5 \cdot 115) = 52{,}300\text{ bps}$$

$$U_{\text{CAN}} = \frac{52{,}300}{250{,}000} = \mathbf{20.92\%} \ll 40\%$$

*(Invariato rispetto a V3.0: anche con entrambi i frame `0x009` e `0x00A` ripetuti ogni `20 ms` in `EMERGENCY`, il carico sale al massimo a **`24.7%`**, sempre ampiamente sotto il `40%`.)*

---

## 5. Protocollo UART (`ESP32-S3 ↔ G0`) e Regole del Gateway

* **Fisico:** `115200 bps`, `8N1`, full-duplex, 3.3 V diretti (`ESP32 GPIO17 TX → G0 PA3 RX`, `ESP32 GPIO16 RX ← G0 PA2 TX`, `GND`), `USART2` di `G0`.
* **Ricezione su `G0`:** DMA circolare + Idle Line Interrupt come trasporto; il parser è la **FSM byte-oriented guidata da `LEN`** implementata in codice condiviso (`firmware/common/uart_bridge.c/.h`), così due pacchetti consecutivi senza pausa di Idle vengono separati correttamente.
* **Framing (max 14 byte ≈ `1.22 ms`):**

```text
+------+------+-------------+-----+--------------------+----------+
| 0xAA | 0x55 | CAN_ID (2B) | LEN | PAYLOAD (0..8 B)   | CRC8_U   |
+------+------+-------------+-----+--------------------+----------+
  SOF0   SOF1    uint16 LE    u8    identico al CAN      u8
```

* **`CRC8_U`:** stesso CRC-8, calcolato su `[CAN_ID (2 B), LEN, PAYLOAD]`. Il `PAYLOAD` contiene il `crc8` del frame CAN originale — calcolato da **`H7`/`G4`** in discesa e da **`G0`** in salita — che il gateway `ESP32-S3` **non ricalcola mai**: la protezione è quindi **end-to-end in entrambe le direzioni** (copre anche corruzioni su UART o in RAM del gateway).
* **Carico:** `ESP32 → G0` 1 pacchetto / 20 ms = **6.1%**; `G0 → ESP32` 2 pacchetti / 20 ms = **12.2%** (`0x30C` a ogni ciclo, `0x314` nei cicli pari, `0x31C` nei dispari).

**Regole del Gateway `ESP32-S3`:**

1. **ESTOP senza filtri:** ogni `0x009` / `0x00A` con CRC valido viene inoltrato subito a `G0`, qualunque sia il master attivo.
2. **Selezione del master (simmetrica, senza ping-pong):** all'avvio `active_master_node = NODE_H7`. Il gateway inoltra solo il comando del master attivo; commuta sull'altro supervisore **solo se** il comando del master attivo manca da `> 60 ms` **e** arriva un comando valido dall'altro. Il rientro su `H7` avviene quindi solo quando `G4` smette di emettere `0x20A` (§6.4).
3. **Perdita totale:** nessun comando valido da `> 120 ms` ⇒ `active_master_node = NODE_NONE` e invio a `G0` su UART di un frame `ESTOP` sintetico (`CAN_ID = 0x00B`, ossia `PRIORITY=0, MSG_TYPE=1, SRC_NODE=NODE_ESP32`, `stop_reason = STOP_COMM_LOST`, `hard_lock = 0`, solo su tratta UART verso `G0`, ripetuto ogni `20 ms`).
4. **Telemetria `G0 → CAN`:** ogni pacchetto UART valido (`0x30C`, `0x314`, `0x31C`) riarma `g0_alive` (scade dopo `60 ms`) e viene pubblicato su `TWAI`.
5. **Controllo Remoto 8BitDo BLE → `0x40B` (`20 ms`):** il task BLE su **Core 0** acquisisce i report HID (change-only) del controller 8BitDo, normalizza gli assi in `−1000..+1000` (deadzone `±5%`), imposta `joy_valid = 1` finché il link BLE è attivo (supervisionato dal Link-Layer Timeout `1.0 s`), e trasmette **`0x40B`** su `TWAI` ogni `20 ms`. Sul fronte di pressione di **`BTN1` (`btn_estop = 1`)**, `0x40B` viene trasmesso **immediatamente** (senza attendere il tick di `20 ms`) così `H7` e `G4` entrano in `SYS_MODE_EMERGENCY` entro `< 10 ms`.
6. **Diagnostica propria (`0x513`, `200 ms`):** riporta `uart_link_ok`, `g0_alive`, `active_master_node`, `bt_joy_connected` e i contatori errori, permettendo ai supervisori di distinguere un guasto di `G0`, del controller BLE o del gateway.

**Fail-safe autonomo su `G0`:** nessun `0x209` / `0x20A` valido e fresco per **`> 120 ms`** ⇒ `PWM = 0` + `uart_timeout_stop = 1`. `G0` abilita i motori solo con `sys_mode ∈ {NORMAL, DEGRADED}` e `enable_motors = 1`.

---

## 6. Consenso Distribuito `H7–G4`, Diversità e Cambi di Modo

### 6.1 Diversità di Livello 2 (`REQ-OBB-15`)

* **`H7` (Primario):** supervisione modellata in **MATLAB/Stateflow** (modello primario `H7_Supervisor`, generato con Embedded Coder) + mantenimento rotta con **Heading PID + `MotionEC`** (`LSM6DSV16BX` + `LIS2MDL` a **50 Hz**, frequenza minima della libreria).
* **`G4` (Secondario):** supervisione modellata in **un secondo modello MATLAB/Stateflow progettato indipendentemente** (`G4_Supervisor`, sviluppato da un membro diverso del team con struttura/gerarchia distinta, generato con Embedded Coder); rotta basata su **`yaw_rate` + encoder**, indipendente dal magnetometro di `H7`.
* Diversità hardware e sensori: `STM32H725 + SPI/MCP2515 + LSM6DSV16BX` contro `STM32G474 + FDCAN + LSM6DSR (via G0)`.

### 6.2 Regole di Consenso (ogni `20 ms`)

1. **Veto di sicurezza:** se una board non isolata dichiara `SYS_MODE_EMERGENCY` vince l'arresto. Il derating applicato è `max(derating_H7, derating_G4)`.
2. **Accordo:** stesso `maneuver_cmd`, `|v_H7 − v_G4| ≤ 50 mm/s` e `|w_H7 − w_G4| ≤ 200 mrad/s` ⇒ `H7` emette `0x209`.
3. **Disaccordo:** `H7` prevale (Traccia §2), emette `0x209` con la propria decisione e registra l'evento nel log. Dopo **10 cicli consecutivi (`200 ms`)** `H7` isola `G4` e passa in Degradata.
4. **Isolamento logico:** la board superstite ignora proposte e veto del partner nel Consenso, ma continua a usare le sue partizioni sensoriali finché CRC e `seq_cnt` sono validi. I frame `ESTOP` restano **sempre** efficaci (regola 1 del gateway).

### 6.3 Isolamento su Timeout Heartbeat (`> 60 ms`) — *Fail-Operational Simmetrico*

* **Caduta `H7`:** `G4` la isola, entra in Degradata ed emette `0x20A`. Poiché `0x40B` arriva da `ESP32-S3`, il rover resta **guidabile dal controller 8BitDo al `50%`**, con arresto completo diretto su qualsiasi sonar (`< 100 cm`, frontale `< 150 cm`) e disabilitazione delle manovre autonome (evitamento dinamico, rotazione di svincolo, Heading PID).
  * *Vincolo operativo (Manuale Operativo):* durante l'isolamento di `H7` il rover non dispone di `ToF` (**cliff detection**), `VBAT` né `heading` (`MotionEC`); la guida degradata è quindi ammessa solo su superficie piana sotto controllo visivo dell'operatore.
* **Caduta `G4` *(migliorata in V5)*:** `H7` la isola e resta master in Degradata. Poiché il controller 8BitDo (`0x40B`) **non dipende più da `G4`**, il rover resta **pienamente guidabile al `50%`** sotto protezione di **`ToF 8×8` (ostacoli `< 15 cm` e Cliff `> 25 cm`), `IMU` (`±20°`) e `VBAT`**, senza manovre autonome a lungo raggio basate sui sonar (`REQ-OBB-10/11/14`).
* **Caduta `ESP32-S3`:** `H7` e `G4` rilevano `g0_esp_lost` + `joy_lost` (`> 60 ms`) e comandano arresto; simultaneamente `G0` taglia il PWM via watchdog autonomo (`> 120 ms`).
* La perdita delle partizioni di proprietà della board isolata **non** conta come guasto aggiuntivo ai fini di `REQ-OPZ-05`.

### 6.4 Latch di Emergenza e Protocollo di Ripristino (*Rearm*)

* Un frame `ESTOP` (`0x009`, `0x00A` o `0x00B`) o lo scatto del watchdog portano `G0` in **latch** (PWM a zero, driver disabilitato). `G0` esce dal latch solo ricevendo un `ACTUATION_CMD` valido con `sys_mode ≠ EMERGENCY`, `enable_motors = 1` e `v_ref = w_ref = 0`.
* **`hard_lock = 1`** (riarmo solo con power-cycle): `STOP_ACTUATOR_FAULT`, `STOP_ODOM_FAULT`, `STOP_MOTOR_STALL`, **`STOP_DUAL_IMU_FAULT`** *(solo doppio guasto IMU `G0 + H7`)*, `STOP_BATTERY_CRIT`. **`hard_lock = 0`** (riarmabile): `STOP_USER_BUTTON`, `STOP_THERMAL_CRIT` (solo dopo rientro a `< 47 °C`), `STOP_COMM_LOST`.
* **Uscita da `EMERGENCY`:** (1) rover fermo (`|v_meas| < 10 mm/s`), (2) causa rimossa e nessun guasto `hard_lock`, (3) controller 8BitDo connesso (`joy_valid = 1`) e stick centrato, (4) pressione di **`BTN2`** (`Start`, fronte di salita in `0x40B`).
* **Uscita da `DEGRADED`:** automatica per cause reversibili (termico, batteria) dopo isteresi verificata per `≥ 3 s`. Dopo l'isolamento di una board il ritorno a `NORMAL` richiede rover fermo, partner valido da `≥ 1 s` e `BTN2`; se il master era `G4`, questo smette di emettere `0x20A` e il gateway rientra su `H7`.
* **Perdita controller 8BitDo (Fault 7):** non entra in `EMERGENCY`; la marcia riprende da sola quando il controller si riconnette via BLE (`joy_valid = 1`) con stick centrato.

---

## 7. Matrice FDIR a 3 Categorie (Sez. 4 Traccia + `REQ-OPZ-05`)

> [!IMPORTANT]
> **Disambiguazione su `G0`** tramite encoder + `yaw_rate` + `PA15_EN_FAULT`: distingue i guasti 3, 4, 5 e 8. Con IMU di `G0` guasta la discriminazione non è più possibile: qualsiasi incoerenza PWM/encoder viene trattata come `STOP_ODOM_FAULT`.

**Categoria A — Sicurezza Attiva Reversibile** *(non è un guasto; gestita dal supervisore con `maneuver_cmd`, mai con `ESTOP`)*: sonar `< 70 cm` (`REQ-OBB-11`) e `< 75 cm` (`REQ-OBB-14`), ToF `< 15 cm`, Cliff `> 25 cm`, `Pitch > +20°` (arresto, eseguito anche localmente da `G0`), `Pitch < −20°` (frenata dinamica). La marcia riprende appena la condizione rientra.

**Categoria B — Guasti Critici → Safe Stop (`SYS_MODE_EMERGENCY`, `DERATING_STOP`, frame `ESTOP`):**

| # | Malfunzionamento | Rilevazione | Azione |
| :-: | :--- | :--- | :--- |
| **2** | Doppia board (`H7` + `G4`) | Nessun `0x209`/`0x20A` valido per `> 120 ms` (watchdog `G0` + regola 3 gateway `0x00B`) | `G0` taglia il PWM autonomamente |
| **3** | Singolo attuatore | Comando rettilineo: **un encoder `≈ 0` CON imbardata reale** (`\|yaw_rate\| > ω_th`) ⇒ `mot_L_fault` o `mot_R_fault` | Safe Stop + log |
| **4** | Doppio attuatore | **`PA15_EN_FAULT == LOW`** a comando attivo ⇒ `mot_L_fault` **e** `mot_R_fault` | Safe Stop + disabilitazione `STSPIN240` |
| **5** | Odometria | Comando rettilineo: **un encoder `≈ 0` (o salto incoerente) MA `\|yaw_rate\| ≈ 0`** ⇒ `enc_L_fault` o `enc_R_fault` | Safe Stop |
| **8** | Stallo motori | `abs(v_ref) > 50 mm/s` con **entrambe** `abs(v_meas) < 10 mm/s`, `\|yaw_rate\| ≈ 0` e driver sano (`PA15_EN_FAULT == HIGH`) per `> 300 ms` ⇒ `motor_stall` | `G0` taglia il PWM → Safe Stop |
| **9** | Termico critico | `T_G4 ≥ 60 °C` continui per `≥ 3.0 s` (15 cicli da 200 ms) | `0x00A` (`STOP_THERMAL_CRIT`) |
| — | Batteria critica | `V_bat < 6.0 V` | `0x009` (`STOP_BATTERY_CRIT`) |
| **6** *(doppio)* | IMU di `G0` **e** di `H7` guaste | `imu_fault = 1` e `imu_h7_ok = 0` | Safe Stop (nessuna protezione di pendenza) |

**Categoria C — Guasti Non Critici / Degradabili:**

| # | Malfunzionamento | Rilevazione | Azione |
| :-: | :--- | :--- | :--- |
| **1** | Singola board | Heartbeat assente `> 60 ms`, oppure disaccordo per 10 cicli (solo `H7` → `G4`) | Isolamento + Degradata `50%` (§6.3, guidabile in entrambi i casi) |
| **6** | IMU singola | `G0`: errore I2C / `WHO_AM_I` / campioni congelati (`imu_fault`); `H7`: `imu_h7_ok = 0`; oppure `\|pitch − pitch_h7\| > 10°` *(confronto su `0x314` vs `0x311` a 25 Hz)* | Degradata `50%`. Se cade l'IMU di `G0` la protezione `±20°` usa `pitch_h7` da `0x311` (25 Hz); se cade quella di `H7` l'heading è invalido e l'Heading PID è disattivato |
| **7** | Controllo remoto (8BitDo BLE) | `joy_valid == 0` (disconnessione BLE / LL Supervision Timeout `1.0 s`) oppure `0x40B` assente `> 60 ms` | `CMD_BRAKE_SMOOTH` → Motori Fermi finché il controller non torna connesso e centrato |
| **9** *(warn)* | Termico | `T_G4 ≥ 50 °C` (rientro `< 47 °C`) | Degradata `50%` |
| — | Batteria bassa | `V_bat < 6.6 V` per `2.0 s` (rientro `> 6.9 V`) | Degradata `50%` |
| — | Percezione parziale | ToF guasto con sonar sani, oppure un solo sonar laterale guasto | Degradata `50%` |

**Regola combinatoria `REQ-OPZ-05`:**

* `0` guasti non critici → **`DERATING_NONE` (`100%`)**
* `1` → **`DERATING_50_PCT`** + arresto diretto su ostacoli
* `≥ 2` compatibili *(es. board persa + `T_warn`, IMU singola + ToF)* → **`DERATING_30_PCT`** + arresto diretto su ostacoli
* Combinazione incompatibile *(sonar **e** ToF persi, sonar frontale perso con `G4` attiva, entrambe le IMU)* → **`DERATING_STOP`** (Safe Stop)

---

## 8. Task Set FreeRTOS, Precedenze e Modi Operativi (Baseline RTSA)

* **Politica:** **Priority-based Preemptive**, priorità assegnate per **Deadline Monotonic**; `configTICK_RATE_HZ = 1000`; `vTaskDelayUntil` / `osDelayUntil` per i periodici; `#ifdef RTSA_STUB_MODE` per la consegna con stub.
* **Analisi di schedulabilità:** i task set contengono sporadici e deadline `D < T`, quindi l'Utilization Bound è solo un primo controllo: la verifica formale va fatta con la **Response Time Analysis**.
* **Precedenze (zero doppi timer sullo stesso periodo):** le precedenze sincrone (*Task Notifications / Event Groups*) valgono **solo fra task della stessa MCU**. Nelle catene a `20 ms` (`MEMS → Supervisor` su `H7`, `MotorPID/IMU → UART_Tx` su `G0`), **solo il task produttore ha un timer `osDelayUntil(20 ms)`**; il task consumatore è *event-driven* (bloccato sulla notifica con timeout di sicurezza). Su `G4`, avendo spostato il joystick su `ESP32-S3`, `T_G4_Supervisor` è l'unico task a `20 ms` ed è quindi un periodico autonomo. I dati provenienti da altre MCU si leggono dallo Stato Globale locale con **Mutex a Priority Inheritance + `last_rx_tick`**: mai attese bloccanti su un frame remoto.
* **Cambi di modo:** vietato `vTaskSuspend()` asincrono su task che usano Mutex/SPI/SD. I task non critici (es. `T_H7_SDLog`) leggono un **Event Group di modalità** fuori dalle sezioni critiche e si auto-sospendono in un *safe point* durante `EMERGENCY`. Il ripristino segue §6.4.
* **Misura dei WCET:** su `H7` e `G4` contatore `DWT->CYCCNT` + pin GPIO di trace; su `G0` (Cortex-M0+, **senza** `DWT->CYCCNT` e **senza FPU**) un timer hardware free-running a `1 µs` + toggle GPIO. Su `G0` minimizzare `float` e trigonometria nel ciclo a `10 ms`.

### 8.1 `G0` — `STM32G071CBT6`

| Task | Tipo | $T_i$ | $D_i$ | Prio | Funzione e Precedenze |
| :--- | :--- | :---: | :---: | :-: | :--- |
| `T_G0_Emergency` | Sporadico | — | 5 ms | **5** | `0x009`/`0x00A`/`0x00B`, watchdog `> 120 ms`, `Pitch > +20°`, `PA15_EN_FAULT`, stallo: azzera il PWM e disabilita `STSPIN240` |
| `T_G0_MotorPID` | Periodico | **10 ms** | 10 ms | **4** | Encoder `TIM2/3` → Uniciclo → **2× PID (`Ts = 10 ms`) Anti-Windup** → Rampa Smooth → Odometria Midpoint → PWM. Ogni 2 cicli notifica `EV_ENC_RDY` |
| `T_G0_UART_Rx` | Sporadico | *(~20 ms)* | 10 ms | **3** | Risvegliato da DMA/Idle `USART2`: FSM `uart_bridge.c`, verifica `CRC8_U` e `crc8`, aggiorna setpoint (Mutex), riarma il watchdog |
| `T_G0_IMU` | Periodico | **20 ms** | 20 ms | **2** | `LSM6DSR` (`I2C2`) a 50 Hz → `Pitch`, `Roll`, `yaw_rate`, check locale `±20°` e coerenza encoder/gyro → `EV_IMU_RDY` *(trasmesso su CAN `0x314` nei cicli pari = 25 Hz)* |
| `T_G0_UART_Tx` | Sincr. *(event-driven)* | *(20 ms)* | 20 ms | **1** | **Precedenza (senza timer proprio):** attende `EV_ENC_RDY & EV_IMU_RDY` (con timeout) → invia `0x30C`, più `0x314` (cicli pari) o `0x31C` (dispari) |

### 8.2 `H7` — `STM32H725IGT6`

| Task | Tipo | $T_i$ | $D_i$ | Prio | Funzione e Precedenze |
| :--- | :--- | :---: | :---: | :-: | :--- |
| `T_H7_Emergency` | Sporadico | — | 10 ms | **7** | `btn_estop` da `0x40B`, ricezione `0x00A`, batteria critica → invia `0x009`, forza `v_ref = 0` su `0x209`, notifica il *safe-suspend* a `T_H7_SDLog` |
| `T_H7_CAN_Rx` | Sporadico | *(ISR `EXTI`)* | 10 ms | **6** | Legge `MCP2515` su `SPI5` (Mutex SPI), valida `crc8` e `seq_cnt`, aggiorna Stato Globale (`0x40B`, ecc.) e timestamp |
| `T_H7_MEMS` | Periodico | **20 ms** | 15 ms | **5** | `LSM6DSV16BX` + `LIS2MDL` a 50 Hz → `MotionEC` → heading e `pitch/roll/yaw_rate` → ogni 2 cicli (25 Hz) invia **`0x311` (`CAN_H7_IMU`)** → **sblocca** `T_H7_Supervisor` |
| `T_H7_Supervisor` | Sincr. *(event-driven)* | *(20 ms)* | 20 ms | **4** | **Precedenza (senza timer proprio):** sbloccato da `T_H7_MEMS`. Timeout `60 ms`, automa **Stateflow H7** (consenso, FDIR, Heading PID, evitamento) → `0x109`, `0x209` |
| `T_H7_ToF_Percep` | Periodico | **50 ms** | 50 ms | **3** | Polling non bloccante `vl53l8cx_check_data_ready` (nuovo frame ogni ~67 ms) → 3 zone + Cliff → invia `0x419` con l'ultimo heading |
| `T_H7_Health` | Periodico | **100 ms** | 100 ms | **2** | Timer d'isteresi termico/batteria; ogni 2 cicli legge `VBAT` (`ADC3`) e invia `0x519` |
| `T_H7_SDLog` | Periodico | **200 ms** | 200 ms | **1** | Svuota il ring-buffer di log (mai sul bus del `MCP2515`); auto-sospeso in `EMERGENCY` |

### 8.3 `G4` — `STM32G474RE` *(semplificata in V5: 5 task)*

| Task | Tipo | $T_i$ | $D_i$ | Prio | Funzione e Precedenze |
| :--- | :--- | :---: | :---: | :-: | :--- |
| `T_G4_Emergency` | Sporadico | — | 10 ms | **5** | `btn_estop` da `0x40B`, ricezione `0x009`, termico critico → invia `0x00A` (ripetuto `20 ms`) e, se master, `0x20A` con `v_ref = 0`. *(Sonar `< 70 cm` NON passa di qui.)* |
| `T_G4_CAN_Rx` | Sporadico | *(ISR `FDCAN1`)* | 10 ms | **4** | Legge la FIFO `FDCAN1`, valida `crc8` e `seq_cnt`, aggiorna Stato Globale (`0x40B`, `0x109`, ecc.) e timestamp; sveglia `T_G4_Emergency` su `btn_estop = 1` |
| `T_G4_Supervisor` | Periodico | **20 ms** | 20 ms | **3** | Unico task a `20 ms` su `G4` (`osDelayUntil(20 ms)`). Timeout `60 ms`, automa **Stateflow G4** (in diversità) → `0x10A`; se `H7` è isolata emette **`0x20A`** |
| `T_G4_Sonar_TDM` | Periodico | **30 ms** | 30 ms | **2** | 1 ping `HC-SR04` per ciclo (`L → F → R`) con Input Capture `TIM1`, tracking `180–3000 ms` → `0x412` |
| `T_G4_Temp_Health` | Periodico | **200 ms** | 200 ms | **1** | Temperatura `ADC1`, conteggio `3.0 s` (15 cicli) → `0x50A` |

### 8.4 Gateway & BLE Host `ESP32-S3-N16R8` *(Dual-Core FreeRTOS, latenza gateway `< 2 ms`)*

La separazione esplicita sui due core Xtensa LX7 isola completamente il traffico radio BLE dal ponte hard real-time `CAN ↔ UART2`:

| Task | Core | Tipo | $T_i$ | Prio | Funzione |
| :--- | :-: | :--- | :---: | :-: | :--- |
| `T_ESP_CAN2UART` | **Core 1** | Sporadico *(bloccato su `twai_receive`)* | *(~20 ms)* | **5** | Regole 1–3 di §5 (`ESTOP` diretto, failover simmetrico `60 ms`, `0x00B` dopo `120 ms`), incapsula con `uart_bridge.c` e invia su `UART2` |
| `T_ESP_UART2CAN` | **Core 1** | Sporadico *(bloccato su `uart_read_bytes`)* | *(~20 ms)* | **5** | Decodifica `0x30C`/`0x314`/`0x31C` con FSM `uart_bridge.c`, verifica `CRC8_U`, pubblica su `TWAI` senza ricalcolare il CRC interno |
| *Stack BLE HID* | **Core 0** | Event-driven *(NimBLE / Bluepad32 BLE)* | — | *(sys)* | Scansione, pairing e callback notifiche HID del controller **8BitDo**; aggiorna lo stato locale (Mutex) e sveglia `T_ESP_BT_Joy` su fronte `BTN1` |
| `T_ESP_BT_Joy` | **Core 0** | Periodico + evento `BTN1` | **20 ms** | **4** | Applica deadzone `±5%`, verifica freschezza report BLE (`< 200 ms`) e trasmette **`0x40B CAN_ESP32_JOYSTICK`** su `TWAI` |
| `T_ESP_Diag` | **Core 0** | Periodico | **200 ms** | **2** | Trasmette `0x513 CAN_ESP32_DIAG` (con `bt_joy_connected`) e log diagnostico su `UART0` (`1 Hz`) |

---

## 9. Differenze Rispetto a V3.0

| Tema | V5.0 adotta | Rispetto a V3.0 |
| :--- | :--- | :--- |
| Controllo remoto | **Controller 8BitDo Bluetooth LE (BLE HID)** connesso ad **`ESP32-S3-N16R8`** | V3.0 prevedeva joystick analogico 3.3 V + 2 pulsanti fisici cablati su `G4` |
| Frame Joystick CAN | **`0x40B CAN_ESP32_JOYSTICK`** (`BO_ 1035`, `Tx: ESP32`, `Rx: H7, G4`, stesso DLC `7 B` e layout) | V3.0 usava `0x40A CAN_G4_JOYSTICK` (`Tx: G4`, `Rx: H7`) |
| Diagnostica ESP32 (`0x513`) | Aggiunto bit **`bt_joy_connected`** (`bit 5`, ex riservato) | V3.0 aveva `bit 5..7` tutti riservati |
| Fail-operational su caduta `G4` | **`H7` mantiene il controllo remoto (`0x40B`)** e resta guidabile in Degradata `50%` (protetta da ToF + IMU) | In V3.0 la caduta di `G4` causava anche `joy_lost` (arresto immediato) |
| Hardware ESP32 | **`ESP32-S3-N16R8`** (`TWAI` su `GPIO4/5` con partitore, `UART2` su `GPIO17/16`, BLE-only, dual-core) | V3.0 citava ESP32 classico (`GPIO21/22`, dove `GPIO22` non esiste su S3) |
| Task Set `G4` e `ESP32-S3` | Rimosso `T_G4_Joy_Sense` (`T_G4_Supervisor` periodico autonomo `20 ms`); aggiunto `T_ESP_BT_Joy` su Core 0 | V3.0 aveva 6 task su `G4` e 3 task su `ESP32` |
| ESTOP perdita totale su UART | Specificato **`0x00B`** (solo su tratta UART verso `G0`, ripetuto `20 ms`) | In V3.0 l'ID sintetico non era esplicitato |
| Modulo UART condiviso | `firmware/common/uart_bridge.c/.h` condiviso tra `ESP32-S3` e `G0` | In V3.0 non era ancora implementato |

---

## 10. Punti Aperti (da chiudere prima del congelamento)

1. **Modello esatto 8BitDo & mappatura tasti (`BTN1`/`BTN2`):** confermare la modalità **BLE HID** supportata dal controller 8BitDo disponibile (l'`ESP32-S3` non ha Bluetooth Classic) e fissare i tasti fisici per `BTN1` (E-Stop), `BTN2` (Rearm) e stick di guida.
2. **Limiti cinematici (`v_max_nom`, `w_max_nom`, `a_max`, `a_smooth`):** confermare dopo l'identificazione dei motori (EDC); ricalcolare §2.1 se cambiano.
3. **Soglie batteria (`H7`):** dipendono dal pacco reale (NiMH 6×AA o Li-Ion 2S).
4. **Soglie `ω_th` / `Δω_th`** della disambiguazione su `G0`: da tarare a banco.
5. **Budget WCET degli stub:** da assegnare nella relazione RTSA dopo le prime misure reali.

*(Chiusi rispetto a V3.0: spostamento `FDCAN1` su `PA11/PA12`, bus CAN `G4 ↔ ESP32-S3` a `250 kbps / SP 75%`, loopback `UART2`, aggiornamento `minirover.dbc` + `minirover.c/.h` a V5.0 con `0x40B` e `bt_joy_connected`, `T_G4_Sonar_TDM` su `G4`, unificazione `rover_protocol.h` in `firmware/common/`, unit test host e tool di esportazione deliverable.)*

---

## 11. Repository, Licenze e Stato del Codice

1. **Tre pacchetti di consegna (Traccia §5),** generati da un unico sviluppo integrato:
   * `minirover-rtsa`: progetti FreeRTOS `H7`, `G4`, `G0` con `RTSA_STUB_MODE`, analisi di schedulabilità e trace.
   * `minirover-edc`: modelli MATLAB/Simulink e librerie C (PID, cinematica, rampa, ToF a 3 zone, Pitch/Roll) con annotazione delle parti auto-generate.
   * `minirover-aes`: sistema integrato per le 4 unità, UML + Stateflow, Fritzing + foto/video, suite di test, 3 manuali, video finale.
2. **Licenze:** intestazione **`GPL-2.0-or-later` + Doxygen** (commenti in inglese) su tutti i file scritti dal team; annotare i file generati (`cantools`, CubeMX, Embedded Coder). **Non modificare** le intestazioni dei file vendor ST (`Drivers/`, `Middlewares/`, BSD-3-Clause o `SLA0095`).
3. **Stato allineamento codice e deliverable a V5.0:**
   * **`firmware/common/` & `tests/unit_protocol/`:** `rover_protocol.h`, `minirover.c/.h` (da `docs/minirover.dbc` v5.0 con `0x40B` e `bt_joy_connected`), `rover_crc8.c/.h`, `uart_bridge.c/.h` e suite unit test host allineati a V5.0.
   * **`firmware/stm32g4_supervisor/`:** CAN `250 kbps` (`PA11/PA12`), `T_G4_Temp_Health` (`0x50A`), `T_G4_CAN_Rx`, `T_G4_Emergency` (`0x00A`) e `T_G4_Sonar_TDM` (`0x412`) operativi e verificati a banco; da aggiungere ricezione `0x40B` e `T_G4_Supervisor` (`G4_Supervisor` Stateflow).
   * **`firmware/esp32_gateway/`:** `T_ESP_CAN2UART`, `T_ESP_UART2CAN` e `T_ESP_Diag` (`0x513`) operativi e verificati a banco con `G4`; da aggiungere Host BLE HID (`T_ESP_BT_Joy` su Core 0) e TX di `0x40B`.
   * **`firmware/stm32h7_supervisor/` & `firmware/stm32g0_motors/`:** da implementare (prossimi step: `SPI5 + HW-184/MCP2515` + FreeRTOS su `H7`, motori/PID/IMU/UART2 su `G0`).
   * **`tools/export_deliverables.py`, `Doxyfile`, `docs/official/Relazione_*.md`:** allineati a V5.0 (`16` frame CAN con `0x40B`, `ESP32-S3` dual-core BLE, 5 task su `G4`, 7 task su `H7`, entrambi i supervisori in Stateflow indipendenti).
