
# Prüfstand für automatische Türantriebe — EN 16005 & IEC 61508 Steuerungspipeline

[![Sprache: C99](https://img.shields.io/badge/Sprache-C99%20(Bare--Metal)-blue.svg)]()
[![Normen: EN 16005](https://img.shields.io/badge/Normen-EN%2016005%20%2F%20IEC%2061508-orange.svg)]()
[![Architektur: HAL + FSM](https://img.shields.io/badge/Architektur-HAL%20vtable%20%2B%20DRAKON%20FSM-green.svg)]()

Ein Bare-Metal-C99-Prototyp und durchgängiger Entwicklungs-Workflow zur Demonstration von **modellbasierter Hinderniserkennung (Einklemmschutz)**, **automatischer Einlernfahrt (Teach-In)** und **diversitärer Sensorredundanz** für automatische Türsysteme gemäß **EN 16005** und **IEC 61508**.

![Aufbau des Olimex-Prüfstands](docs/images/bench_setup.jpg)
*Abbildung 1: Hardware-Aufbau des Tischprüfstands — `OLIMEXINO-32U4`-Mikrocontroller, `UEXTx5`-Busverteiler, fest montiertes Magnetometer `MOD-MAG` (`MAG3110`), Permanentmagnet an der beweglichen Greiferbacke (`ROBOT-GRIP`) sowie `USB-SERIAL-F`-Verbindung zum Linux-Host `A20-OLinuXino-LIME`.*

---

## 1. Projektziel, Entwicklungs-Pipeline & „Stepping Hardware“-Ansatz

### Zielsetzung dieser Aktivität
Das primäre Ziel dieses Projekts besteht darin, **die erforderlichen Komponenten, Schnittstellen und die durchgängige Entwicklungs-Pipeline im Rahmen eines modernen Embedded-Projektmanagement-Prozesses zu validieren** — von der Sicherheitsanforderung über den visuellen Entwurf des Zustandsautomaten (**DRAKON**) bis hin zur hardwareunabhängigen C99-Firmware (**HAL**) und Echtzeit-Telemetrie unter Linux. Es handelt sich bewusst nicht um die vollständige Nachbildung einer industriellen **Hardware-in-the-Loop-(HIL)-Testumgebung** oder einer zertifizierten Serienhardware.

### Warum Übergangshardware („Stepping Hardware“) + strikte HAL/FSM-Trennung?
Um Regelungsalgorithmen schnell und effizient auf realer Physik zu erproben, wurde bewusst handelsübliche **Übergangshardware (COTS Stepping Hardware)** (`ATmega32U4` + Modellbau-Mikroservo + mechanischer Greifer) eingesetzt. Gerade die konstruktiven Imperfektionen dieser Mechanik (ca. `0,5 mm` Zahnflankenspiel beim Anfahren sowie erhöhte Reibung am Ende des Schließwegs) bieten ideale Bedingungen für die Validierung der **modellbasierten Einlernfahrt (Teach-In)** und der **dynamischen Störgrößenausblendung**.

Um jegliche Abhängigkeit von der Übergangshardware auszuschließen, ist die Firmware durch eine **C99-Funktionszeigertabelle (`door_hal_t`)** und einen deterministischen **endlichen Zustandsautomaten (FSM)** ohne dynamische Speicherallokation (`malloc`) vollständig gekapselt. Für den Übergang auf eine Seriensteuerung (SIL 2 / PL d) muss lediglich die Low-Level-HAL-Schicht ausgetauscht werden.

### Gap-Analyse: Übergangsprüfstand vs. Industrielle Seriensteuerung (EN 16005 / SIL 2)

| Teilsystem | Übergangsprüfstand (Aktueller PoC) | Industrielles Serienziel (EN 16005 / IEC 61508 SIL 2) |
| :--- | :--- | :--- |
| **Haupt-MCU** | 8-Bit `ATmega32U4` (16 MHz, einkanalig, ohne FPU) | Zweikanalige Lockstep- oder asymmetrische 32-Bit-MCU (z. B. STM32H7 / TMS570) mit MPU, ECC-RAM und externem Windowed-Watchdog |
| **Laufzeitumgebung** | Deterministischer Bare-Metal-Superloop + Timer1-ISR | Zertifiziertes RTOS (SafeRTOS / Zephyr SIL) oder zeitgesteuerter zyklischer Scheduler (TTCE) |
| **Aktorik & Antrieb** | Analoger Mikroservo `MS-1.3-9` (50 Hz PWM, Kunststoffgetriebe) | 24V/48V-3-Phasen-BLDC-Motor mit FOC, aktiver Kurzschlussbremsung und zweikanaligem Quadratur-/SinCos-Encoder |
| **Kraftbegrenzung & Sensorik** | Diversitäre Redundanz: `MAG3110` (Position) + `MPU6050` (Stoß/Drehrate) + `A0`-Shunt | FOC-Motorstrom-/Drehmomentbeobachter + zertifizierte aktive Infrarot-Lichtvorhänge (EN 16005) + redundanter Encoder-Abgleich |
| **Feldbus & Diagnose** | 3,3V-UART (`115200 8-N-1`) + `UEXT`-I2C (`100 kHz`) | Galvanisch getrennter **CANopen**- oder **RS-485**-Bus (Gebäudeautomation & Serviceterminal) |
| **Firmware-Updates** | `avrdude` über USB-Bootloader / `A20-OLinuXino-LIME` | **Kryptografisch signiertes OTA** (ECDSA/SHA-256), **Secure Boot** und Dual-Bank-A/B-Rollback |

---

## 2. Systemarchitektur & Hardware-Implementierung

### Zweistufige industrielle Architektur
1. **Echtzeit-Sicherheitskern (`OLIMEXINO-32U4` / Bare-Metal C99):**
   * Erzeugt jitterfreie 50-Hz-PWM-Signale über `Timer1` (`PB5 / D9`) mit einstellbarer Bewegungsglättung (`Sm: 0..50 ms/Schritt`).
   * Speichert kalibrierte Endlagen (`min_us`, `max_us`) und Geschwindigkeitsprofile im internen **EEPROM** (geschützt durch Magic-Word `0xA55A` und Plausibilitätsprüfungen).
   * Führt beim Systemstart eine automatische I2C-Bus-Erkennung (`100 kHz` TWI mit Hardware-Timeouts) durch, sodass fehlende oder defekte Module (`MOD-OLED` `0x3C`, `MOD-MAG` `0x0E`, `MOD-MPU6050` `0x68`) gemeldet werden, ohne die Steuerung zu blockieren.
2. **Telemetrie- & Diagnose-Host (`A20-OLinuXino-LIME` / Debian Linux):**
   * Direkte Verbindung über ein 3,3V-`USB-SERIAL-F`-Kabel an den `UEXT`-Anschluss (`Pin 2: GND`, `Pin 3: TXD`, `Pin 4: RXD`).
   * Unterstützt sowohl interaktive Konsolendiagnose (`minicom`) als auch eine native C++-**wxWidgets**-Oszilloskop-Anwendung zur Aufzeichnung von CSV-Messreihen.

![Minicom Live-Telemetrieausgabe](docs/images/minicom_console.jpg)
*Abbildung 2: Live-Diagnoseausgabe in `minicom` (`/dev/ttyUSB0`, `115200 8-N-1`) mit EEPROM-Kalibrierungsdaten, automatischer Erkennung des `MOD-MAG` (`0x0E`) und Echtzeit-Magnetfeldwerten (`|M|: 13600 → 8224`) während der Schließbewegung.*

---

## 3. Sensorcharakterisierung & Erwartete Signalverläufe

### Empirische Messwerte am Prüfstand (Kalibrierter Hub `1270..1790 µs`)
Bei der Inbetriebnahme wurde der geräuschlose mechanische Arbeitsbereich zwischen **`1270 µs` (vollständig geöffnet)** und **`1790 µs` (vollständig geschlossen)** ermittelt:

| Betriebszustand | PWM-Puls (`µs`) | `MAG3110` (`X, Y, Z`) | `MAG3110` Metrik `\|M\|` | `MPU6050` `Gyro_Z` (LSB) | `MPU6050` `Jerk` (LSB) | `ADC A0` Shunt (`mV`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Offen (`o`)** | `1270` | `+13220, -2520, -8850` | **`~24.600`** | `-22 .. -27` *(Nullpunkt-Offset)* | `40 .. 60` *(Grundrauschen)* | `~110 mV` *(Ruhestrom)* |
| **Mittelstellung (`c`)** | `1500` | `+7030, -1192, -5378` | **`~13.600`** | `+35 .. +65` *(Fahrt)* | `150 .. 400` *(Normal)* | `~180 mV` *(Bewegung)* |
| **Geschlossen (`l`)** | `1790` | `+3850, -840, -2830` | **`~7.500`** | `-24` *(Stillstand)* | `50` | `~210 mV` *(Endreibung)* |
| **Hinderniskontakt** | `~1620` | Plateau (`~10.200`) | **Plateau (`d\|M\|/dt ≈ 0`)** | **Rückprall `-100+` → `0`** | **Peak `2.000 .. 3.000`** | **Anstieg `> 600 mV`** |

![Olimex Türantriebs-Prüfstand — Nominale Telemetrie](docs/images/door_trace_nominal.png)

### Erwartete Mehrkanal-Telemetriekurven (Schließzyklus + Hindernis-Reversierung)
> *Hinweis: Die folgenden Signalverläufe basieren auf den real gemessenen Eckwerten des Prüfstands (`1270..1790 µs`). In der nächsten Ausbaustufe werden diese Referenzkurven durch hochauflösende CSV-Aufzeichnungen aus der `wxWidgets`-Oszilloskop-Software ersetzt.*

```text
1. PWM-Sollwert (us) — Trapezprofil mit unverzögerter Reversierung nach EN 16005
1800 |                                          [HINDERNIS!]
1620 |                                  ......./ \
1500 |                  .............../          \ (Sofortige Reversierung -> AUF)
1270 |_________________/                           \_______________________
     0ms             150ms (Getriebespiel)       480ms                  750ms

2. Positionsmetrik |M| = |X|+|Y|+|Z| (MOD-MAG 0x0E) — Monotoner Gradient & Plateau
24600| \
18000|  \____ (Anfahrspiel ausgeblendet)
10200|       \___________________________/--------\ (Plateau: d|M|/dt = 0)
 7500| - - - - - - - - - - - - - - - - - - - - - - \_______________________
     0ms             150ms                       480ms                  750ms

3. Winkelgeschwindigkeit Gyro_Z & Beschleunigungsruck Jerk (MOD-MPU6050 0x68, DLPF 42 Hz)
+3000|                                           ▲  Jerk-Spitze (2000-3000 LSB)
 +100|        /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|
  -25|_______/ (Nullpunkt-Bias ~ -25 LSB)        |  \______________________
 -120|                                           ▼  Gyro-Rückprall (-100+ LSB)
     0ms             150ms                       480ms                  750ms

4. Motorstrom-Shuntspannung an ADC7 / Pin A0 (1,5-Ohm-Shunt, 2,56V Referenz)
750mV|                                          /‾‾\ (Blockierstrom > 600mV)
200mV|        /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾/    \
110mV|_______/                                       \_____________________
     0ms             150ms                       480ms                  750ms
```

---

## 4. Sicherheitslogik nach EN 16005 & IEC 61508 (FSM)

Zur Umsetzung der Kraftbegrenzungsprinzipien nach **EN 16005** (dynamische Spitzenkraft $\le 150\text{ N}$, statische Restkraft $\le 80\text{ N}$, kinetische Energie $\le 1{,}69\text{ J}$ im Niedrigenergiebetrieb) sowie der Diagnoseanforderungen nach **IEC 61508** nutzt der Zustandsautomat vier deterministische Schutzmechanismen:

1. **Einlernfahrt (`STATE_CALIBRATING` / Teach-In):** Ermittelt im Ruhezustand den Nullpunkt-Offset des Gyroskops (`~ -25 LSB`), erfasst die hindernisfreien Endlagen `MAG_OPEN` (`~24.600`) und `MAG_CLOSED` (`~7.500`) und blendet die bekannte mechanische Reibung auf den letzten 3 % des Schließwegs aus.
2. **Anfahrmaskierung (`0..150 ms`):** Unterdrückt die Stillstandserkennung während des Ausgleichs des Zahnflankenspiels, während die Stoßerkennung aktiv bleibt.
3. **Zweikanalige Hinderniserkennung (`STATE_CLOSING` $\rightarrow$ `STATE_OBSTACLE_REVERSE`):**
   * **Harter Aufprall (Impact):** Sofortige Reversierung bei `Accel_Jerk > 1800` oder `Gyro_Z_net < -50` außerhalb der Endlagen-Dämpfungszone.
   * **Weiches Einklemmen (Stall / Pinch Cross-Check):** Sofortige Reversierung, wenn der PWM-Sollwert aktiv schließt (dPWM/dt > 0), MAG_CLOSED noch nicht erreicht ist und gleichzeitig |Gyro_Z_net| < 15 UND |d|M|/dt| < 60 (oder A0_Shunt > 600 mV) detektiert werden.
4. **Sicherer Zustand (STATE_FAULT):** Abschaltung der PWM-Ausgabe bei I2C-Bus-Timeout, eingefrorenen Sensorwerten oder Überschreitung der maximalen Fahrzeit (t > 1,3 × T_TRAVEL_MS).

## 5. Kompilierung & Inbetriebnahme

```bash
bash avr-gcc -mmcu=atmega32u4 -Os -std=c99 -Wall \ main.c hal_olimexino.c i2c_master.c mod_mag.c mod_mpu6050.c mod_oled.c \
         -o door_bench.elf avr-objcopy -O ihex -R .eeprom door_bench.elf door_bench.hex 

avrdude -p atmega32u4 -c avr109 -P /dev/ttyACM0 -b 57600 -D -U flash:w:door_bench.hex:i 
```

### Interaktive Terminalsteuerung (minicom)

```bash 
minicom -D /dev/ttyUSB0 -b 115200
``` 

* [+] / [-] — PWM-Puls schrittweise um ±5 µs verstellen
* [o] / [l] / [c] — Sanfte Fahrt in die gespeicherte Position MIN, MAX oder MITTE (1500 µs)
* [m] / [M] — Aktuelle Position als MIN oder MAX im EEPROM speichern (mit Plausibilitätsprüfung gegen Verwechslung)
* [[] / []] — Bewegungsglättung anpassen (0..50 ms/Schritt)
* [t] — Überstromschutz am A0-Shunt ein-/ausschalten (Schwellwert 600 mV)
* [r] — I2C-Bus im laufenden Betrieb neu scannen (0x3C, 0x0E, 0x68)

## 6. Roadmap (Nächste Iteration)

1. Implementierung des deterministischen Binär-/CSV-Trace-Modus (STATE_CALIBRATING & STATE_CLOSING).
2. Fertigstellung der C++-wxWidgets-Oszilloskop-Anwendung auf dem A20-OLinuXino-LIME und Ersatz der Referenzkurven durch reale Hardware-Aufzeichnungen.
3. Einbindung der visuellen DRAKON-Zustandsdiagramme zusammen mit den generierten C99-Übergangstabellen.
