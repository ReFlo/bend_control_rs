# Firmware STM32F103C8T6 („Blue Pill“) – Echtzeit-Coprozessor (Variante B)

Der Mikrocontroller zählt beide Encoder **in Hardware** (Timer im
Encoder-Modus x4, verlustfrei bis weit über 100 000 Flanken/s), führt den
Biegeablauf aus `bend-core` in einem 10-kHz-Interrupt aus, schaltet die
Relais und wertet Fern-Start/-Stopp aus. Der Raspberry Pi ist nur noch
Bedienoberfläche und schickt Parameter und Befehle über eine serielle
Verbindung (`bend-proto`).

> **Sicherheitshinweis:** Der Software-STOPP ersetzt keinen fest
> verdrahteten NOT-HALT. Der NOT-HALT muss die Ventile/den Antrieb
> unabhängig von Pi und Mikrocontroller abschalten.

## Verhalten

| Thema | Verhalten |
|---|---|
| Nach Reset | Relais aus, keine Parameter, Winkel **nicht genullt**, Start **gesperrt**. Start wird abgelehnt, bis der Pi `SetParams` geschickt **und** den Winkel genullt hat. |
| Start-Sperre (`InhibitStart`) | Der Pi sendet sie beim Verbindungsaufbau (nach `Hello` mit `SetParams`/`SetTarget`), bei jeder Änderung und nach einem erkannten Neustart des STM32: gesetzt, solange auf der Oberfläche die Einstellungsseite oder ein Nullstellungs-Dialog offen ist. Solange sie gesetzt ist, werden Fern-START und `Start` mit „Einstellungen oder Dialog geöffnet“ (`StartError::Inhibited`) abgelehnt. Nach einem Reset ist sie gesetzt, bis der Pi seinen Zustand schickt. Der STM32 meldet sie im Statustelegramm; der Pi sendet sie erneut, solange sie von seinem Zustand abweicht (verlorenes Telegramm). Wirkt **nie** auf STOPP und beendet keine laufende Biegung. |
| Parameter (`SetParams`) | Abgelehnt (`CommandRejected`) während einer Biegung und wenn die Totzeit vor einem Richtungswechsel unter 50 ms liegt (`reverse_deadtime_us` < `MIN_REVERSE_DEADTIME_US`); die bisherigen Parameter bleiben dann gültig. |
| Steuertakt | TIM2-Interrupt mit 10 kHz (Priorität 1): Zähler lesen, 16 → 64 bit erweitern, Ablaufsteuerung, Relais schreiben. |
| Fern-STOPP (PB14) | Erste fallende Flanke → EXTI-Interrupt (höchste Priorität) schaltet die Relais **sofort** per Registerzugriff ab. Solange der Eingang aktiv ist, wird jede laufende Biegung gestoppt; ein Start in dieser Zeit wird mit „STOPP ist gedrückt“ abgelehnt, ohne dass ein Relais anzieht. |
| Fern-START (PB15) | Eingang muss einmal losgelassen gewesen sein und dann ≥ 300 µs ununterbrochen aktiv sein (Abtastung mit 10 kHz). Ein Tastendruck = ein Start, mit dem zuletzt vom Pi gesetzten Sollwinkel (`SetTarget`). |
| Verbindungsüberwachung | Nach dem ersten gültigen Telegramm: > 200 ms kein gültiges Telegramm → Relais aus, Fehler „Verbindung zur Steuerung verloren“ (muss quittiert werden). |
| Watchdog | IWDG ≈ 100 ms, wird nur aus der Hauptschleife gefüttert und nur, wenn der 10-kHz-Takt läuft. Nach einem Watchdog-Reset meldet die Firmware den Fehler „Watchdog ausgelöst“. |
| Panic | Interrupts aus, Relais aus (direkter Registerzugriff), warten auf den Watchdog-Reset. |
| HardFault / unbehandelter Interrupt | Relais sofort aus (direkter Registerzugriff), beim Default-Handler zusätzlich Interrupts aus; warten auf den Watchdog-Reset. |
| Protokollversion | 3 (`bend_proto::PROTO_VERSION`; 3 = Start-Sperre, auch im Status). Der Pi verbindet sich nur mit gleicher Version – Firmware und Oberfläche immer zusammen aktualisieren. |
| Status | Alle 5 ms ein Statustelegramm (Winkel, Länge, Relais, Phase, Fehler, Eingänge, Empfangsfehler, Start-Sperre); Ereignisse (`Finished`, `StartRejected`, `CommandRejected`, `Hello`) direkt davor. |

Die gesamte Entscheidungslogik steckt in der Bibliothek
[`crates/bend-mcu`](../../crates/bend-mcu) und wird am PC getestet
(`cargo test -p bend-mcu`). Diese Firmware verbindet sie nur mit der
Hardware.

## Pinbelegung

| Funktion | Pin | 5-V-tolerant | Peripherie | Anschluss |
|---|---|---|---|---|
| Winkel-Encoder A | PB6 | ja | TIM4 CH1 | über Pegelwandler (siehe unten) |
| Winkel-Encoder B | PB7 | ja | TIM4 CH2 | über Pegelwandler |
| Längen-Encoder A | PA8 | ja | TIM1 CH1 | über Pegelwandler |
| Längen-Encoder B | PA9 | ja | TIM1 CH2 | über Pegelwandler |
| Relais AUF | PB12 | ja | GPIO Push-Pull, High = ein | Relaistreiber + **externer Pull-down 10 kΩ** |
| Relais AB | PB13 | ja | GPIO Push-Pull, High = ein | Relaistreiber + **externer Pull-down 10 kΩ** |
| Fern-STOPP | PB14 | ja | GPIO + EXTI14, interner Pull-up | Taster/Optokoppler gegen GND, aktiv Low |
| Fern-START | PB15 | ja | GPIO, interner Pull-up | Taster/Optokoppler gegen GND, aktiv Low |
| UART TX | PA2 | **nein** | USART2 TX (DMA1 Kanal 7) | Pi GPIO15 (RXD, Pin 10) |
| UART RX | PA3 | **nein** | USART2 RX (DMA1 Kanal 6) | Pi GPIO14 (TXD, Pin 8) |
| USB D− / D+ | PA11 / PA12 | ja | USB FS | Micro-USB der Blue Pill (nur Feature `usb`) |
| Status-LED | PC13 | nein | GPIO, aktiv Low | LED auf der Platine |
| SWD | PA13 / PA14 | – | Debug | ST-Link |
| GND | GND | – | – | gemeinsame Masse mit Pi und Pegelwandlern |

Status-LED: langsames Blinken (0,5 s) = Verbindung zum Pi steht, schnelles
Blinken (0,1 s) = keine Verbindung.

Die Pinbelegung steht im Code in `src/pins.rs`; die Register-Konstanten
dort und die Felder von `Board` müssen dieselben Pins beschreiben.

### Relais und Reset

Während eines Resets und bis zur ersten Programmzeile sind alle Pins
hochohmige Eingänge. Die **externen Pull-down-Widerstände an PB12/PB13**
halten die Relaistreiber in dieser Zeit sicher aus. Die Firmware setzt die
Relais-Pins als allererstes (noch vor der Takteinrichtung) auf Low und
schaltet sie dann auf Push-Pull.

Die Relaiskarte wird nicht direkt vom Pin betrieben: Ein Transistor- oder
MOSFET-Treiber (bzw. eine Relaiskarte mit Optokoppler-Eingang, die mit
3,3 V sicher schaltet) ist nötig. Die Polarität (High = Relais an) vor der
Erstinbetriebnahme mit abgeklemmtem Antrieb prüfen.

### Pegelanpassung für 24-V-Encoder und -Eingänge

Die verwendeten Eingänge sind 5-V-tolerant (FT), **nicht** 24-V-fest.

* **Encoder mit 24-V-Gegentakt- oder PNP-Ausgang:** je Spur ein
  schneller Optokoppler (z. B. 6N137, H11L1, oder ein digitaler Isolator wie
  ISO7741 mit Spannungsteiler davor) mit Pull-up auf 3,3 V. Langsame
  Optokoppler wie PC817 sind für die Flankenraten des Längenanschlags
  (bis ≈ 80 000 Flanken/s) **zu langsam**.
* **Encoder mit NPN-/Open-Collector-Ausgang:** Pull-up direkt auf 3,3 V
  oder 5 V (z. B. 2,2 kΩ) – der Encoder zieht gegen GND; Encoder-GND mit
  Mikrocontroller-GND verbinden. Die internen Pull-ups (≈ 40 kΩ) sind
  zusätzlich aktiv, reichen aber allein bei längeren Leitungen nicht.
* **Encoder mit RS-422 (A/A̅, B/B̅):** Leitungsempfänger, z. B. AM26LV32
  (3,3-V-Versorgung).
* Das Hardware-Eingangsfilter der Timer unterdrückt Impulse < ≈ 0,9 µs.
* **Fern-START/-STOPP mit 24 V:** Optokoppler (PC817 reicht hier), Ausgang
  gegen GND an PB14/PB15, Pull-up intern. Ein offener Eingang gilt als
  „nicht betätigt“; der STOPP-Taster sollte daher zusätzlich in den
  fest verdrahteten Sicherheitskreis eingebunden sein.

## Verbindung zum Raspberry Pi

### Variante UART (Standard, Feature `uart`)

Robust auch bei Blue-Pill-Klonen mit falschem USB-Pull-up (R10). 921 600 Bd,
8N1, Pegel 3,3 V (PA2/PA3 sind **nicht** 5-V-tolerant – der Pi hat
ebenfalls 3,3 V).

| Blue Pill | Raspberry Pi (40-pol. Leiste) |
|---|---|
| PA2 (TX) | GPIO15 / RXD (Pin 10) |
| PA3 (RX) | GPIO14 / TXD (Pin 8) |
| GND | GND (z. B. Pin 6) |

In Variante B sind GPIO14/15 frei (die alten Encoder-Leitungen entfallen).
Auf dem Pi in `/boot/firmware/config.txt`:

```
enable_uart=1
dtoverlay=disable-bt     # PL011 (ttyAMA0) auf GPIO14/15, Bluetooth aus
```

und die serielle Konsole abschalten (`sudo raspi-config` → Interface
Options → Serial Port: Login-Shell **nein**, Hardware **ja**). Die
Schnittstelle ist dann `/dev/ttyAMA0` (`serial_port` in `Settings.INI`).

### Variante USB (Feature `usb`)

USB CDC-ACM über die Micro-USB-Buchse (VID:PID `16c0:27dd`), auf dem Pi
`/dev/ttyACM0`. Viele Blue-Pill-Klone haben an D+ einen 10-kΩ- statt
1,5-kΩ-Pull-up (R10); dann meldet sich das Gerät nicht oder unzuverlässig
an → R10 tauschen bzw. 1,8 kΩ von PA12 nach 3,3 V parallel löten, oder die
UART-Variante verwenden.

## Bauen

Benötigt: Rust stable mit dem Target `thumbv7m-none-eabi`
(`rustup target add thumbv7m-none-eabi`).

```sh
cd firmware/stm32f103
cargo build --release                                   # UART (Standard)
cargo build --release --no-default-features --features usb   # USB
```

Das ELF liegt unter `target/thumbv7m-none-eabi/release/bend-fw-stm32f103`.
Die CI baut beide Varianten und prüft, dass sie in 64 KiB Flash / 20 KiB RAM
passen.

## Flashen

### Mit ST-Link und probe-rs (empfohlen)

```sh
cargo install probe-rs-tools --locked
cargo run --release            # = probe-rs run --chip STM32F103C8 …
# oder nur flashen:
probe-rs download --chip STM32F103C8 target/thumbv7m-none-eabi/release/bend-fw-stm32f103
```

Verdrahtung ST-Link ↔ Blue Pill: SWDIO, SWCLK, GND, 3,3 V (4-polige
Leiste am Ende der Platine). Klone mit „CKS32“- oder „CS32“-Chip ggf. mit
`--allow-erase-all` bzw. als `STM32F103C8` erzwingen.

### Über den seriellen Bootloader (stm32flash, ohne ST-Link)

Möglich direkt vom Raspberry Pi über dieselben UART-Leitungen, allerdings
über **USART1**: PA9 (TX) / PA10 (RX) – PA9 ist im Betrieb Längen-Encoder
B, den Encoder zum Flashen also abklemmen.

```sh
cargo install cargo-binutils && rustup component add llvm-tools
cargo objcopy --release -- -O binary bend-fw.bin
# BOOT0-Jumper auf 1, Reset drücken
stm32flash -w bend-fw.bin -v -g 0x08000000 /dev/ttyAMA0
# BOOT0-Jumper zurück auf 0, Reset
```

Verdrahtung dafür: Pi GPIO14 (TXD) → PA10, Pi GPIO15 (RXD) → PA9, GND.

## Inbetriebnahme (am Gerät, später)

1. Ohne Antrieb: Relaisausgänge mit Multimeter/LED prüfen – nach Reset,
   nach Panic (z. B. Firmware ohne Pi starten) und bei gezogenem USB/UART
   müssen beide aus sein.
2. Encoder-Richtung prüfen (Winkel steigt beim Hochfahren); sonst
   `angle_invert`/`length_invert` in `Settings.INI`.
3. Fern-STOPP während einer Bewegung, mit Oszilloskop Zeit Flanke → Relais
   aus messen (erwartet: wenige µs bis zum Pin).
4. Pi-Dienst stoppen während einer Bewegung → Relais spätestens nach 200 ms
   aus, Fehler „Verbindung zur Steuerung verloren“.
5. Erste Biegungen mit kleinem `max_angle`.
