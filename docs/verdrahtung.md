# Verdrahtungsplan

Dieser Plan beschreibt die Signalverdrahtung der Steuerung für beide Varianten:

* **Variante A**: nur Raspberry Pi 3B+. Das ist der bestehende Aufbau mit denselben GPIOs wie die Python-Version.
* **Variante B**: Raspberry Pi 3B+ mit STM32F103C8T6 („Blue Pill“) als Echtzeit-Coprozessor. Die Encoder zählt der STM32 in Hardware.

Die Pinbelegungen stammen aus dem Code. Bei Abweichungen gilt der Code:

* Variante A: `crates/bend-io-linux/src/pins.rs` (`PinConfig::default`)
* Variante B: `firmware/stm32f103/src/pins.rs`

> **⚠ Sicherheit**
>
> * Der Software-STOPP ersetzt **keinen** fest verdrahteten NOT-HALT. NOT-HALT-Taster und Endschalter müssen den Antrieb **unabhängig von der Steuerung** abschalten, z. B. über einen Sicherheitsschaltkreis bzw. ein Sicherheitsrelais im Lastkreis des Motors (EN ISO 13850, EN ISO 13849-1).
> * Arbeiten an 230 V/400 V (Motor, Schütze, Netzteil) nur durch eine Elektrofachkraft.
> * Alle Signale in diesem Plan sind Kleinspannung. Die GPIOs des Raspberry Pi vertragen **nur 3,3 V**, sie sind nicht 5-V-tolerant.

---

## 1. Übersicht

```mermaid
flowchart LR
    subgraph A["Variante A – nur Pi"]
        direction LR
        EW1[Winkel-Encoder] -->|A/B| PI1[Raspberry Pi 3B+]
        EL1[Längen-Encoder] -->|A/B| PI1
        RS1[Fern-START / -STOPP] --> PI1
        PI1 -->|GPIO20/21| RK1[Relaiskarte] --> SCH1[Schütze AUF/AB]
        PI1 -->|DSI/HDMI| D1[Touch-Display]
    end
    subgraph B["Variante B – Pi + STM32F103"]
        direction LR
        EW2[Winkel-Encoder] -->|A/B| MCU[STM32F103<br/>Blue Pill]
        EL2[Längen-Encoder] -->|A/B| MCU
        RS2[Fern-START / -STOPP] --> MCU
        MCU -->|PB12/PB13| RK2[Relaiskarte] --> SCH2[Schütze AUF/AB]
        MCU <-->|UART 921600 Bd<br/>oder USB| PI2[Raspberry Pi 3B+]
        PI2 -->|DSI/HDMI| D2[Touch-Display]
    end
    NH[NOT-HALT + Endschalter<br/>fest verdrahtet] -.->|unterbricht Lastkreis| SCH1
    NH -.-> SCH2
```

---

## 2. Variante A – nur Raspberry Pi

### 2.1 Pinbelegung (40-polige Stiftleiste)

| Funktion | BCM-GPIO | Stift (physisch) | Richtung | Pegel / Bias | Bemerkung |
|---|---|---|---|---|---|
| Relais **AUF** (Biegewange hoch) | GPIO20 | 38 | Ausgang | High = Relais an | externer Pull-down 10 kΩ nach GND |
| Relais **AB** (Biegewange runter) | GPIO21 | 40 | Ausgang | High = Relais an | externer Pull-down 10 kΩ nach GND |
| Fern-**START** | GPIO23 | 16 | Eingang | aktiv Low, interner Pull-up | Taster/Optokoppler gegen GND |
| Fern-**STOPP** | GPIO24 | 18 | Eingang | aktiv Low, interner Pull-up | Taster/Optokoppler gegen GND, ohne Entprellung |
| Winkel-Encoder **A** (CLK) | GPIO15 | 10 | Eingang | interner Pull-up | GPIO15 = UART-RXD, serielle Konsole muss aus sein |
| Winkel-Encoder **B** (DT) | GPIO18 | 12 | Eingang | interner Pull-up | |
| Längen-Encoder **A** (CLK) | GPIO13 | 33 | Eingang | interner Pull-up | |
| Längen-Encoder **B** (DT) | GPIO19 | 35 | Eingang | interner Pull-up | |
| 3,3 V (Pull-ups, Optokoppler-Ausgänge) | – | 1, 17 | – | max. ≈ 50 mA gesamt | **nicht** zur Versorgung der Encoder |
| 5 V (Relaiskarte, 5-V-Encoder) | – | 2, 4 | – | aus dem Pi-Netzteil | Netzteil ≥ 2,5 A |
| GND | – | 6, 9, 14, 20, 25, 30, 34, 39 | – | – | gemeinsame Masse aller Signale |

Die Taster-Pins der alten Drehgeber (`sw_gpio` 14 und 26 in `hardware.py`) werden nicht mehr verwendet und können unbeschaltet bleiben.

### 2.2 Schaltbild

```
  Winkel-Encoder                         Raspberry Pi 3B+
  ──────────────                         ────────────────
    A (CLK) ───────────────────────────► Stift 10  GPIO15
    B (DT)  ───────────────────────────► Stift 12  GPIO18
    GND     ─────────────────────────┬── Stift  6  GND
                                     │
  Längen-Encoder                     │
  ──────────────                     │
    A (CLK) ───────────────────────────► Stift 33  GPIO13
    B (DT)  ───────────────────────────► Stift 35  GPIO19
    GND     ─────────────────────────┤
                                     │
  Fern-START  (Schließer gegen GND) ───► Stift 16  GPIO23
  Fern-STOPP  (Schließer gegen GND) ───► Stift 18  GPIO24
                                     │
                                     │   Stift 38  GPIO20 ──┬────────► IN1 ┐
                                     │                     10k             │ Relaiskarte
                                     │   Stift 40  GPIO21 ──┼──┬─────► IN2 │ (aktiv High)
                                     │                      │ 10k          │
                                     ├──────────────────────┴──┴── GND ────┤
                                     │   Stift  2  5V  ────────────── VCC ─┘
                                     │
                                     └── GND  (gemeinsame Masse)

  Relaiskarte K1 (AUF) ──► Spule Schütz AUF  ┐  Wendeschütze, gegenseitig
  Relaiskarte K2 (AB)  ──► Spule Schütz AB   ┘  elektrisch verriegelt;
                                                NOT-HALT im Lastkreis
```

### 2.3 Hinweise zu Variante A

1. **Relais-Pull-downs (Pflicht):**
   * Von GPIO20 und GPIO21 je 10 kΩ nach GND. Damit bleiben die Relais aus, solange der Pi bootet, abgestürzt ist oder bend-control nicht läuft.
   * Zusätzlich setzt `config.txt` die Pins schon beim Einschalten auf Ausgang/Low (`gpio=20,21=op,dl`).
   * `cmdline.txt` enthält `pinctrl_bcm2835.persist_gpio_outputs=n`. Siehe `deploy/`.
2. **Relaispolarität prüfen:**
   * Die Software schaltet mit **High = Relais an**, wie die Python-Version.
   * Viele Relaismodule mit Optokoppler sind **aktiv Low** (Eingang Low = Relais an). Mit so einer Karte würden die Pull-downs die Relais **einschalten**. Die Karte muss deshalb aktiv High sein, oder sie bekommt einen invertierenden Transistortreiber.
   * Vor der ersten Inbetriebnahme **bei abgeklemmtem Motor** messen.
3. **Relaiskarte und Schütze:**
   * Die Relaiskontakte schalten nur die Steuerspulen der Wendeschütze.
   * Die Wendeschütze AUF/AB müssen zusätzlich **elektrisch gegeneinander verriegelt** sein (Öffner des jeweils anderen Schützes in Reihe). Die Software verhindert „beide an“ ebenfalls, ersetzt die Hardware-Verriegelung aber nicht.
4. **Encoder-Pegel:**
   * Die Pi-Eingänge vertragen max. 3,3 V.
   * **Open-Collector/NPN-Encoder:** Ausgang direkt an den GPIO. Interner Pull-up (≈ 50 kΩ), bei Leitungen > 1 m zusätzlich externer Pull-up 2,2 kΩ auf **3,3 V**. Encoder-GND mit Pi-GND verbinden.
   * **5-V-/24-V-Gegentakt- oder PNP-Encoder:** Pegelwandler bzw. schnelle Optokoppler (6N137, H11L1) oder ein digitaler Isolator. PC817 ist für den Längenanschlag zu langsam.
   * **RS-422-Encoder (A/A̅, B/B̅):** Leitungsempfänger, z. B. AM26LV32 mit 3,3 V.
5. **Grenze von Variante A:**
   * Der Pi verliert bei schneller Handbewegung am Längenanschlag Flanken (bis ≈ 80 000 Flanken/s).
   * bend-control **erkennt** das in aller Regel, verhindert es aber nicht: Achse wird „nicht genullt“, laufende Biegung bricht mit „Encoderfehler“ ab.
   * Bekannte Lücke: Eine B- und eine A-Flanke, die der Kernel im selben GPIO-Interrupt bearbeitet, meldet er in GPIO-Nummern-Reihenfolge statt in zeitlicher Reihenfolge; der Zähler wäre dann ohne Fehlermeldung um 4 falsch. Zwei Flanken auf verschiedenen Leitungen mit weniger als 4 µs Abstand der Kernel-Zeitstempel werden deshalb ebenfalls als Verlust gewertet (Heuristik, deckt den Fall nur teilweise ab). Auch deshalb ist Variante B das Produktionsziel.
   * Messen lässt sich das mit `enc-probe`.
6. **Leitungen:**
   * Encoderleitungen geschirmt und paarweise verdrillt verlegen, getrennt von Motor- und Netzleitungen.
   * Schirm einseitig auf PE bzw. Schaltschrank-Masse legen.

---

## 3. Variante B – Raspberry Pi + STM32F103 („Blue Pill“)

In Variante B hängen **Encoder, Relais und Fern-START/-STOPP am STM32**. Der Pi bedient nur noch die Oberfläche und ist über UART (Standard) oder USB mit dem STM32 verbunden. Die Pi-GPIOs 13, 18–21, 23 und 24 bleiben **unbeschaltet**.

> **Wichtig:** Die Relaiskarte darf in Variante B **nicht** zusätzlich am Pi (GPIO20/21) hängen.

### 3.1 Pinbelegung STM32F103C8T6

| Funktion | STM32-Pin | 5-V-tolerant | Peripherie | Beschaltung |
|---|---|---|---|---|
| Winkel-Encoder A | PB6 | ja | TIM4 CH1 (Encoder-Modus) | über Pegelanpassung (s. 3.4) |
| Winkel-Encoder B | PB7 | ja | TIM4 CH2 | über Pegelanpassung |
| Längen-Encoder A | PA8 | ja | TIM1 CH1 (Encoder-Modus) | über Pegelanpassung |
| Längen-Encoder B | PA9 | ja | TIM1 CH2 | über Pegelanpassung |
| Relais **AUF** | PB12 | ja | GPIO Push-Pull, High = an | Treiber + **externer Pull-down 10 kΩ** |
| Relais **AB** | PB13 | ja | GPIO Push-Pull, High = an | Treiber + **externer Pull-down 10 kΩ** |
| Fern-**STOPP** | PB14 | ja | GPIO + EXTI14, interner Pull-up | gegen GND, aktiv Low; schaltet Relais sofort im Interrupt ab |
| Fern-**START** | PB15 | ja | GPIO, interner Pull-up | gegen GND, aktiv Low; ≥ 300 µs aktiv |
| UART TX → Pi | PA2 | **nein** | USART2 TX | Pi GPIO15 / RXD (Stift 10) |
| UART RX ← Pi | PA3 | **nein** | USART2 RX | Pi GPIO14 / TXD (Stift 8) |
| USB D− / D+ | PA11 / PA12 | ja | USB FS | Micro-USB der Blue Pill (nur Firmware-Feature `usb`) |
| Status-LED | PC13 | nein | GPIO, aktiv Low | LED auf der Platine: langsam blinkend = Link ok, schnell = kein Link |
| SWD (Flashen) | PA13 / PA14 | – | SWDIO / SWCLK | ST-Link: SWDIO, SWCLK, GND, 3V3 |
| BOOT0 | – | – | – | Jumper auf **0** |

### 3.2 Verbindung Pi ↔ STM32 (UART, Standard)

```
  Raspberry Pi 3B+                         Blue Pill (STM32F103C8T6)
  ─────────────────                        ─────────────────────────
  Stift  8  GPIO14 / TXD  ───────────────► PA3  (USART2 RX)
  Stift 10  GPIO15 / RXD  ◄─────────────── PA2  (USART2 TX)
  Stift  6  GND           ──────────────── GND
  Stift  2  5V            ──────────────── 5V   (Versorgung der Blue Pill)
```

* 921 600 Bd, 8N1, 3,3-V-Pegel auf beiden Seiten. Kein Pegelwandler nötig, aber **niemals 5 V an PA2/PA3**.
* Leitungen kurz halten (< 30 cm), am besten auf einer gemeinsamen Trägerplatine.
* Auf dem Pi:
  * `config.txt`: `enable_uart=1` und `dtoverlay=disable-bt`, damit der PL011 als `/dev/ttyAMA0` auf GPIO14/15 liegt.
  * `cmdline.txt`: keine serielle Konsole, also `console=serial0,…` entfernen.
  * `deploy/setup.sh` erledigt das.
* **Alternative USB** (Firmware-Feature `usb`):
  * Micro-USB der Blue Pill an einen USB-Port des Pi. Das Gerät erscheint als `/dev/bend-mcu` (udev-Regel in `deploy/`).
  * Bei Blue-Pill-Klonen mit falschem USB-Pull-up (R10 ≠ 1,5 kΩ) ist UART die robustere Wahl.
  * Bei USB **nicht** zusätzlich den 5-V-Pin vom Pi versorgen.

### 3.3 Schaltbild Variante B

```
                          ┌──────────────────────────────────┐
  Winkel-Encoder ── A ───►│ PB6                         PB12 │──┬──► Treiber/IN1 ─► Relais AUF
     (Pegelanp.)    B ───►│ PB7                              │ 10k
                          │                             PB13 │──┼┬─► Treiber/IN2 ─► Relais AB
  Längen-Encoder ── A ───►│ PA8                              │ 10k
     (Pegelanp.)    B ───►│ PA9      STM32F103C8T6           │  ││
                          │          "Blue Pill"             │  GND
  Fern-STOPP  (→GND) ────►│ PB14                         PA2 │──────► Pi Stift 10 (RXD)
  Fern-START  (→GND) ────►│ PB15                         PA3 │◄────── Pi Stift  8 (TXD)
                          │                              GND │─────── Pi Stift  6 (GND)
       ST-Link ═══ SWD ═══│ PA13/PA14                     5V │─────── Pi Stift  2 (5V)
                          │ BOOT0 = 0                   PC13 │ LED (Platine)
                          └──────────────────────────────────┘
```

### 3.4 Pegelanpassung (Variante B)

Die Encoder- und Relais-Pins des STM32 sind 5-V-tolerant (FT), aber **nicht 24-V-fest**.

| Signalquelle | Anpassung |
|---|---|
| Encoder Open-Collector/NPN | Pull-up 2,2 kΩ auf 3,3 V oder 5 V, Encoder-GND an STM32-GND |
| Encoder 5 V Gegentakt (TTL) | direkt (FT-Pins) |
| Encoder 24 V Gegentakt/PNP (HTL) | schneller Optokoppler je Spur (6N137, H11L1) oder digitaler Isolator mit Spannungsteiler, Ausgang mit Pull-up auf 3,3 V; **kein PC817** (zu langsam für ≈ 80 000 Flanken/s) |
| Encoder RS-422 (A/A̅, B/B̅) | Leitungsempfänger AM26LV32 (3,3 V) |
| Fern-START/-STOPP 24 V | Optokoppler (PC817 genügt), Transistor-Ausgang gegen GND an PB14/PB15 |

Die Timer-Eingangsfilter unterdrücken Impulse kürzer als ≈ 0,9 µs.

### 3.5 Relaistreiber (Variante B)

* Ein STM32-Pin liefert nur wenige mA bei 3,3 V. Die Relaiskarte braucht deshalb einen Transistor-/MOSFET-Treiber oder einen Optokoppler-Eingang, der mit 3,3 V sicher durchschaltet.
* Beispiel mit NPN-Transistor (BC547) je Kanal:
  * Basis über 1 kΩ an PB12 bzw. PB13
  * Emitter an GND
  * Kollektor an die Relaisspule (5 V), Freilaufdiode 1N4148 antiparallel zur Spule
* Die **10-kΩ-Pull-downs an PB12/PB13** halten die Relais während Reset und Boot aus. Bis zur ersten Programmzeile sind alle STM32-Pins hochohmig.
* Polarität wie bei Variante A **mit abgeklemmtem Motor** prüfen: High = Relais an.

---

## 4. Umbau von Variante A auf Variante B

1. Encoderleitungen von Pi GPIO13/15/18/19 abklemmen und über die Pegelanpassung an PA8/PA9 (Länge) bzw. PB6/PB7 (Winkel) legen. A und B dabei nicht vertauschen; falls die Zählrichtung doch falsch ist: `angle_invert` / `length_invert` in `Settings.INI`.
2. Relaiskarte von GPIO20/21 abklemmen und über den Treiber an PB12/PB13 anschließen.
3. Fern-START/-STOPP von GPIO23/24 an PB15/PB14 umklemmen.
4. UART-Verbindung (oder USB) und Versorgung nach 3.2 herstellen.
5. Firmware flashen (siehe `firmware/stm32f103/README.md`).
6. In `Settings.INI` `backend = mcu` setzen und `deploy/setup.sh` für Variante B ausführen.

## 5. Prüfliste vor der ersten Bewegung

* [ ] NOT-HALT und Endschalter schalten den Motor **ohne** Steuerung ab (Test bei ausgeschaltetem Pi).
* [ ] Wendeschütze elektrisch gegeneinander verriegelt.
* [ ] Motor abgeklemmt: Testbiegung (kleiner Winkel) starten: Relais AUF zieht an und fällt nach ≈ 1 s wieder ab (Abbruch wegen Stillstand, da sich die Wange nicht bewegt); Relais AB darf dabei nicht anziehen. Die Diagnoseseite zeigt den Relaiszustand. Bei ausgeschaltetem Pi/STM32 und nach `kill -9 bend-control` sind beide Relais **aus**.
* [ ] Pull-downs gemessen: Relais-Eingang ≈ 0 V, solange die Steuerung nicht schaltet.
* [ ] Encoder: Handbewegung zeigt richtige Richtung und plausiblen Wert. Variante A: `enc-probe` meldet keine illegalen Übergänge bei normaler Geschwindigkeit.
* [ ] Fern-STOPP schaltet sofort ab, auch während START gehalten wird.
* [ ] Solange Fern-STOPP gedrückt ist, startet weder START in der Oberfläche noch Fern-START eine Biegung (auch nicht, wenn STOPP schon beim Einschalten gedrückt ist).
* [ ] Variante B: Pi-Verbindung trennen. Der STM32 schaltet die Relais nach ≤ 200 ms ab und meldet „Verbindung verloren“.
* [ ] Erste Biegungen mit kleinem `max_angle` und kontrollierter Kalibrierung.
