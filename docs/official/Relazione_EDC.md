# Relazione di Progetto — Embedded Digital Controllers (EDC)
**Progetto:** Mini Rover ad Alta Affidabilità (`STEVAL-ROBKIT1`)  
**Autori:** Team ConFiG *(inserire nomi e matricole)*  
**Versione:** 0.2 (Allineata a `docs/ICD_MiniRover_V5.md`)

---

## 1. Parametri Fisici del Sistema (Verificati su `STEVAL-ROBKIT1-2`)

Valori estratti dal firmware ufficiale `STSW-ROBKIT1-2` (`encoder.h`) e verificati sperimentalmente sul rover:

| Parametro | Simbolo | Valore | Unità |
| :--- | :---: | :---: | :---: |
| Raggio ruota | $r$ | `0.0325` (`3.25`) | m (cm) |
| Carreggiata (interasse ruote) | $L$ | `0.115` (`11.5`) | m (cm) |
| Risoluzione encoder | $N_{PPR}$ | `1060` | tick / giro |
| Periodo di campionamento controllo motori | $T_s$ | `0.010` (`10`) | s (ms) |
| Risoluzione PWM (`TIM1` / `TIM16`) | `PWM_MAX` | `49959` | counts |

---

## 2. Identificazione Open-Loop e Modellazione Motori DC

*Modello del primo ordine da identificare:*
$$G(s) = \frac{\Omega(s)}{U(s)} = \frac{K}{\tau \cdot s + 1}$$

* **Procedura sperimentale (M1):** applicazione di un gradino di PWM open-loop (es. 0% → 60% → 0%) su `STM32G071` con acquisizione della velocità **grezza** (senza media mobile a 5 campioni del firmware ST) ogni `10 ms` tramite `TIM17`, sia a vuoto sia a terra sotto carico reale.
* **Parametri identificati:**
  * Motore Destro (DX): $K_{DX} =$ `[TODO — M1]`, $\tau_{DX} =$ `[TODO — M1]` s
  * Motore Sinistro (SX): $K_{SX} =$ `[TODO — M1]`, $\tau_{SX} =$ `[TODO — M1]` s

`[TODO — M1: inserire grafico confronto risposta al gradino reale vs modello identificato G(s) e fit %]`

---

## 3. Progettazione e Tuning PID Discreto (`Ts = 10 ms`) con Anti-Windup

* **Specifiche di progetto:**
  * Tempo di campionamento: $T_s = 10\text{ ms}$.
  * Errore a regime nullo (o $e_{ss} \le 1\%$) al gradino di velocità.
  * Saturazione attuatore (`[0, PWM_MAX]`) gestita tramite **Clamping Anti-Windup** (integrazione bloccata quando l'uscita è satura e l'errore spinge ulteriormente nella saturazione).
* **Legge discreta (Tustin / Backward Euler):**
  `[TODO — M2: inserire equazione alle differenze, valori Kp, Ki, Kd per DX e SX, margini di fase/guadagno e grafici risposta in simulazione vs reale su G0]`

---

## 4. Cinematica Differenziale, Odometria Midpoint e Heading PID

### 4.1 Modello Uniciclo (Cinematica Inversa)
Conversione dei riferimenti $(v, \omega)$ nelle velocità tangenziali/angolari delle ruote $(v_R, v_L)$:
$$v_R = v + \frac{\omega \cdot L}{2}, \qquad v_L = v - \frac{\omega \cdot L}{2}$$

### 4.2 Odometria Midpoint `(x, y, θ)`
A ogni passo $k$ con spostamenti elementari $\Delta s_R, \Delta s_L$:
$$\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad \Delta \theta = \frac{\Delta s_R - \Delta s_L}{L}$$
$$x_{k+1} = x_k + \Delta s \cos\left(\theta_k + \frac{\Delta\theta}{2}\right), \quad y_{k+1} = y_k + \Delta s \sin\left(\theta_k + \frac{\Delta\theta}{2}\right), \quad \theta_{k+1} = \theta_k + \Delta\theta$$

### 4.3 Heading PID + Sensor Fusion (`MotionEC`)
* Integrazione locale su **`STM32H725`** del magnetometro (`LIS2MDL`, `I2C1`) e dell'IMU on-board (`LSM6DSV16BX`, `I2C1`) tramite libreria ST **`MotionEC`** a **`50 Hz`** (frequenza minima richiesta dalla libreria, dentro `T_H7_MEMS` @ `20 ms`) per compensare il drift dell'orientamento $\theta$ durante la marcia rettilinea (`REQ-OBB-05`) e le rotazioni sul posto (`REQ-OBB-07`). In diversità su `G4`, il mantenimento rotta usa `yaw_rate` (`0x314` da `G0`) + encoder, indipendente dal magnetometro di `H7`.

`[TODO — M3 / M6: inserire guadagni Heading PID e confronto traiettoria con/senza compensazione drift]`

---

## 5. Frenata "Smooth" (Rampa di Decelerazione)

* **Profilo analitico (`REQ-OPZ-02`):**
  $$v(t) = \max\left(0,\; v_0 - a_{max} \cdot t\right)$$
* **Scelta dei limiti di decelerazione (valori provvisori ICD v5.0 §2, da confermare dopo M1/M2):**
  * Frenata *smooth* ordinaria (`REQ-OPZ-02`, `REQ-OBB-10`): **`a_smooth = 0.40 m/s²`** (con `v_max_nom = 0.50 m/s` e `t_lat = 150 ms` → `d_stop ≈ 0.39 m`, arresto a ≥ 1.11 m da ostacolo rilevato a 150 cm).
  * Frenata di emergenza (`REQ-OBB-11`): **`a_max = 0.80 m/s²`** (`d_stop ≈ 0.23 m` da 70 cm → arresto a ≥ 0.47 m).

`[TODO — M2: inserire grafico profilo di velocità e corrente/PWM durante frenata smooth]`

---

## 6. Percezione ToF `VL53L8CX` (8×8) a 3 Zone ed Evasione Ostacoli

* **Partizionamento matrice 8×8 (su `STM32H725`, sensore inclinato a `21°`, max `15 Hz` su `SPI3`):**
  * **Settori orizzontali (colonne):** **Left** `0..1` · **Front** `2..5` · **Right** `6..7`.
  * **Separazione verticale (righe):** **righe orizzonte `0..3`** per rilevamento ostacoli ravvicinati; **righe suolo `4..7`** per Cliff Detection (evita falsi Cliff dovuti al tilt di 21°).
* **FSM di evasione e Cliff Detection:**
  * **Ostacolo ravvicinato (`< 15 cm` su righe `0..3`):** arresto immediato, breve inversione (`CMD_REVERSE_EVADE`) e scelta del percorso libero (*Left* vs *Right* in base alla distanza media maggiore).
  * **Cliff Detection (`> 25 cm` su righe `4..7`):** arresto immediato per dislivello/scalino.

`[TODO — M6: inserire diagramma FSM e risultati test con ostacolo e bordo tavolo]`

---

## 7. Stima Inclinazione IMU (Pitch e Roll)

* **Calcolo dall'accelerometro (`LSM6DSR` su `G0` `I2C2` + ridondanza `LSM6DSV16BX` su `H7` `I2C1`):**
  $$\text{Roll} = \operatorname{atan2}(a_y, a_z), \qquad \text{Pitch} = \operatorname{atan2}\left(-a_x, \sqrt{a_y^2 + a_z^2}\right)$$
* **Azioni di sicurezza:**
  * **Salita eccessiva (`Pitch > +20°`):** arresto d'emergenza immediato.
  * **Discesa ripida (`Pitch < -20°`):** attivazione frenata dinamica controllata.

`[TODO — M3: inserire filtraggio passa-basso/complementare e test sperimentale su piano inclinato]`

---

## 8. Simulazioni, Codice Generato e Integrazione nei Task Real-Time

* **Moduli C/C++ consegnati:** elenco file scritti manualmente vs auto-generati con **MATLAB Embedded Coder** (tutti marcati esplicitamente nell'intestazione).
* **Guida all'integrazione in FreeRTOS (RTSA):** mappatura di ogni funzione `*_step()` nel rispettivo task (`T_G0_MotorPID` @ 10 ms, `T_G0_IMU` @ 20 ms, `T_H7_MEMS` @ 20 ms, `T_H7_ToF_Percep` @ 50 ms, `T_H7_Supervisor` @ 20 ms event-driven, `T_G4_Supervisor` @ 20 ms).

`[TODO — M8: completare elenco file e risultati di validazione simulazione vs target]`
