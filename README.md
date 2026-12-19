Schwenkbiegesteuerung in Rust (bend_control_rs)
================================================

Steuerung für eine Schwenkbiegemaschine: Der Bediener stellt am
Touch-Display einen Winkel ein, die Biegewange fährt nach dem Start auf
diesen Winkel, verweilt kurz und fährt zurück in die Grundstellung. Gestartet
und gestoppt werden kann auch über eine Fernbedienung. Für den Blechanschlag
stehen vier Anschläge (Offsets) zur Auswahl.

Dieses Repository ist die vollständige Neuimplementierung der
Python-Version [ReFlo/bend_control](https://github.com/ReFlo/bend_control)
in Rust: gleiche Bedienoberfläche, gleiche `Settings.INI`, gleiche
Pinbelegung – aber ein neuer Steuerkern, eine echtzeitfähige
Encoder-Auswertung und eine Reihe von Sicherheitsfunktionen, die es vorher
nicht gab.

> **Sicherheitshinweis:** Der STOPP-Knopf der Software und der Fern-STOPP
> sind **keine Not-Halt-Einrichtung**. Die Maschine braucht einen fest
> verdrahteten NOT-HALT und Endschalter, die den Antrieb unabhängig von
> Raspberry Pi, Mikrocontroller und Software abschalten (DIN EN ISO 13850,
> sicherheitsbezogene Steuerungsteile nach DIN EN ISO 13849-1). Siehe
> [Sicherheit](#sicherheit).

Inhalt
------

* [Warum Rust, warum neu?](#warum-rust-warum-neu)
* [Architektur](#architektur) – Variante A und B
* [Aufbau des Repositorys](#aufbau-des-repositorys)
* [Bauen und Testen am PC](#bauen-und-testen-am-pc)
* [Pakete für den Raspberry Pi bauen](#pakete-für-den-raspberry-pi-bauen)
* [Installation auf dem Raspberry Pi](#installation-auf-dem-raspberry-pi)
* [Inbetriebnahme](#inbetriebnahme) – Checkliste
* [Settings.INI](#settingsini)
* [Unterschiede zur Python-Version](#unterschiede-zur-python-version)
* [Sicherheit](#sicherheit)
* [Lizenz](#lizenz)

Warum Rust, warum neu?
----------------------

Die Python-Version liest die beiden Drehgeber über `pigpio` →
`pigpio_encoder` → Python-Callbacks. `pigpiod` tastet die Pins zwar robust
ab, aber

* der Decoder von `pigpio_encoder` verwirft bei einer fehlenden Flanke den
  ganzen Zyklus, und Python-Callbacks stauen sich hinter dem GIL – bei
  schneller Bewegung gehen Schritte **unbemerkt** verloren;
* der Stopp-Pfad läuft durch dieselbe Callback-Warteschlange und ist damit
  träge;
* bei einem Absturz oder Hänger der Oberfläche bleiben die Relais im
  letzten Zustand.

Die Neuimplementierung setzt deshalb auf:

* **Rust:** keine Garbage Collection, kein GIL, deterministische Laufzeit;
  der Steuerkern ist `no_std`, rechnet nur mit Ganzzahlen (Encoder-Counts
  und Mikrosekunden) und läuft unverändert auf dem Raspberry Pi **und** auf
  einem Mikrocontroller. Speicher- und Thread-Sicherheit prüft der Compiler;
  `unsafe` gibt es nur an wenigen, dokumentierten Stellen (Echtzeit-Priorität,
  Interrupt-Freigabe der Firmware).
* **Ereignisgesteuerte Echtzeit-Schleife** statt Callbacks: Encoder-Flanken
  mit Kernel-Zeitstempel, Fern-STOPP, Timer und GUI-Befehle laufen in einem
  einzigen `epoll`-Thread mit `SCHED_FIFO`-Priorität zusammen; nach der
  Aufwärmphase allokiert er keinen Speicher mehr (per Test nachgewiesen).
* **Fail-safe:** Relais-Typ ohne „beide an“, Totzeit vor Richtungswechsel,
  Supervisor-Thread, systemd-Watchdog, Hardware-Watchdog, Relais-Abschaltung
  bei Panic, Absturz und Dienststopp.
* **Tests:** rund 300 automatische Tests (Steuerkern als 1:1-Port der
  Python-Tests, Simulator-Szenarien, Protokoll, INI-Kompatibilität,
  Bedienablauf headless, GPIO über den Kernel-Simulator `gpio-sim`) laufen
  in GitHub Actions auf Linux x86-64, Linux arm64 und Windows.

Architektur
-----------

Ein gemeinsamer Steuerkern (`bend-core`: Biegeablauf, Quadratur-Decoder,
Einstellungen, Ziffernblock-Logik) und eine gemeinsame Schnittstelle
(`bend-api`: Befehle, Zustandsabbild, Ereignisse) – darunter drei
austauschbare Backends:

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi 3B+ · Raspberry Pi OS Lite 64-bit"]
        GUI["bend-control<br/>Slint-GUI (KMS/DRM, Touch)<br/>Settings.INI"]
        API(["bend-api<br/>Machine: send / snapshot / events"])
        GUI --> API
        API --> SIM["sim<br/>Simulator (PC)"]
        API --> GPIO["gpio · Variante A<br/>bend-ctl + bend-io-linux<br/>Echtzeit-Thread, gpiocdev"]
        API --> LINK["mcu · Variante B<br/>bend-link<br/>Heartbeat 50 ms"]
    end
    GPIO <-->|"GPIO 13/15/18/19 Encoder<br/>GPIO 20/21 Relais<br/>GPIO 23/24 Fern-START/STOPP"| M1["Maschine"]
    LINK <-->|"UART 921600 Bd oder USB<br/>bend-proto (postcard + COBS + CRC16)"| MCU["STM32F103 · bend-mcu<br/>Hardware-Encoderzähler TIM1/TIM4<br/>10-kHz-Steuertakt, IWDG"]
    MCU <-->|"Encoder, Relais,<br/>Fern-START/STOPP"| M2["Maschine"]
```

Ohne Mermaid-Anzeige:

```
Variante A (nur Pi)                      Variante B (Pi + STM32F103)

+---------------------------+            +---------------------------+
| bend-control (GUI)        |            | bend-control (GUI)        |
|   bend-ctl Echtzeit-Thread|            |   bend-link (seriell)     |
|   bend-io-linux (gpiocdev)|            +-------------+-------------+
+-------------+-------------+                          | UART/USB, Heartbeat
              | GPIO                     +-------------+-------------+
              |                          | STM32F103 (bend-mcu)      |
              |                          |  TIM4/TIM1 Encoder x4     |
              |                          |  10 kHz Ablauf, IWDG      |
              |                          +-------------+-------------+
              |                                        |
     Encoder Winkel/Länge, Relais AUF/AB, Fern-START/-STOPP
```

### Variante A – nur Raspberry Pi (bestehender Aufbau)

Gleiche Verdrahtung wie die Python-Version (Pinbelegung aus `hardware.py`;
vollständiger Plan mit Stiftnummern, Pull-downs und Relaiskarte:
[docs/verdrahtung.md](docs/verdrahtung.md)):

| Funktion | GPIO (BCM) |
|---|---|
| Winkel-Encoder A / B | 15 / 18 |
| Längen-Encoder (Anschlag) A / B | 13 / 19 |
| Relais AUF / AB | 20 / 21 (High = an) |
| Fern-START / Fern-STOPP | 23 / 24 (aktiv Low, Pull-up) |

Der Steuer-Thread (`bend-ctl` mit `bend-io-linux`) läuft mit `SCHED_FIFO 80`
auf der isolierten CPU 3, wartet in `epoll` auf Encoder-Flanken (gpiocdev
v2 mit Kernel-Zeitstempel und Sequenznummern), Fern-Eingänge, Timer und
GUI-Befehle, dekodiert die Flanken x4 und schaltet die Relais mit einem
einzigen `ioctl`. Ein Supervisor schaltet die Relais ab, wenn der Thread
länger als 50 ms nicht reagiert.

**Variante A erkennt Schrittverluste, verhindert sie aber nicht.** Linux
erfasst eine Flanke im Interrupt, liest den Pegel aber erst danach im
IRQ-Thread. Der Längenanschlag erzeugt von Hand bewegt 40 000–80 000
Flanken/s (bisherige Divisoren 10 Counts/° und 20 Counts/mm sind x1-Werte,
intern wird x4 gezählt); verlustfrei schafft reine Pi-Software nur etwa
3 000–10 000 Flanken/s. Verluste werden in aller Regel erkannt (illegaler
Gray-Code-Übergang, Lücke in der Kernel-Sequenznummer, FIFO-Überlauf).
Eine bekannte Lücke: Kommen eine B- und eine A-Flanke so dicht nacheinander,
dass der Kernel beide im selben Interrupt bearbeitet, meldet er sie in der
Reihenfolge der GPIO-Nummer statt der zeitlichen Reihenfolge – der Zähler
läge dann ohne Fehlermeldung um 4 daneben. Zwei Flanken auf verschiedenen
Leitungen mit weniger als 4 µs Zeitstempelabstand werden deshalb ebenfalls
als Verlust gewertet (Heuristik, `encoder_reorder_window_ns`). In allen
diesen Fällen gilt:

* Winkel: laufende Biegung wird mit **„Encoderfehler – Winkel neu nullen“**
  abgebrochen, ein neuer Start ist erst nach erneutem Nullen möglich.
* Länge: der Anschlag gilt als „nicht genullt“ und muss neu genullt werden.

Zum Neu-Nullen öffnet die Oberfläche den Nullstellungs-Dialog („Biegewange
auf Nullstellung fahren …“ bzw. „Anschlag auf Nullstellung fahren …“) von
selbst, sobald die Nullung verloren geht (auch nach einem Neustart des
STM32 in Variante B), ein Start als „Winkel nicht genullt“ abgelehnt wird
oder ein Nullbefehl abgelehnt wurde (z. B. weil die Verbindung zum STM32
noch nicht stand). Daneben geht es jederzeit über die Einstellungsseite
(`CCCCC`, dann „Winkel nullen“ bzw. „Anschlag nullen“).

**Start-Sperre:** Solange die Einstellungsseite oder ein
Nullstellungs-Dialog offen ist, lehnt die Steuerung jeden Start ab – auch
den fest verdrahteten Fern-START – mit der Meldung „Start abgelehnt:
Einstellungen oder Dialog geöffnet“; die Start-Taste ist dann ausgegraut.
Erst zurück auf der Hauptseite ist ein Start wieder möglich. Die Sperre
wirkt nie auf STOPP: Die STOPP-Taste bleibt auf jeder Seite erreichbar,
Fern-STOPP wirkt wie immer. Eine laufende Biegung wird durch das Öffnen der
Einstellungsseite nicht unterbrochen (Nullen ist während einer Biegung ohnehin
nicht möglich). Der Zustand steht in der Diagnose („Start-Sperre“). Der
STM32 (Variante B) startet nach einem Reset gesperrt, bis der Pi beim
Verbindungsaufbau seinen Zustand schickt. Er meldet seine Start-Sperre in
jedem Statustelegramm; weicht sie vom Zustand der Oberfläche ab (gestörtes
Telegramm), sendet der Pi sie erneut, und die Diagnose zeigt den Zustand
des STM32. Die Start-Fehlerseite (keine Steuerung gestartet) kann ohnehin
nichts starten.

### Variante B – Raspberry Pi + STM32F103 „Blue Pill“ (Produktionsziel)

Der Mikrocontroller zählt beide Encoder **in Hardware**: TIM4 (PB6/PB7,
Winkel) und TIM1 (PA8/PA9, Länge) im Encoder-Modus x4 mit digitalem
Eingangsfilter. Ein Hardware-Zähler verpasst keine Flanke, solange die
Flankenrate unter der Timer-Grenze liegt (weit über 1 MHz) – die
Software muss nur noch den Zählerstand lesen. Deshalb ist **Variante B
verlustfrei** und Variante A nicht.

Der 10-kHz-Steuertakt auf dem STM32 liest die Zähler, erweitert sie von 16
auf 64 Bit und führt denselben Biegeablauf (`bend-core`) aus. Fern-STOPP
löst einen Interrupt höchster Priorität aus, der die Relais sofort per
Registerzugriff abschaltet. Der Pi ist nur noch Bedienoberfläche: Er schickt
Parameter und Befehle und bekommt alle 5 ms ein Statustelegramm. Fehlt der
Heartbeat des Pi länger als 200 ms, schaltet der STM32 die Relais ab und
meldet „Verbindung zur Steuerung verloren“. Der unabhängige Watchdog (IWDG,
≈ 100 ms) wird nur gefüttert, solange der Steuertakt läuft; Panic, HardFault
und unbehandelte Interrupts schalten die Relais sofort ab.

Der STOPP-Befehl der HMI wird mit jedem Heartbeat wiederholt, bis ein
Statustelegramm die Steuerung im Ruhezustand mit abgefallenen Relais zeigt –
ein einzelnes gestörtes Telegramm geht so nicht verloren. Ein STOPP während
einer Verbindungsunterbrechung wird beim Wiederaufbau als erstes gesendet;
verliert der Pi die Verbindung während einer Biegung, stoppt er sie
ebenfalls. Startet der STM32 neu, ohne dass die Verbindung abreißt (Reset,
Unterspannung, Watchdog), erkennt der Pi das an der Laufzeit, sendet
Parameter, Sollwinkel und Start-Sperre erneut und meldet „Steuerung wurde
neu gestartet“. Pi und STM32 müssen dieselbe Protokollversion haben
(derzeit 3); nach einem Update der Oberfläche also auch die Firmware neu
flashen, sonst meldet die Oberfläche „Protokollversion der Steuerung …
passt nicht“.

Verbindung wahlweise per UART (GPIO14/15 ↔ PA3/PA2, 921 600 Bd, Standard)
oder USB-CDC (`/dev/bend-mcu`). Details, Pinbelegung, Pegelwandler und
Flashen: [firmware/stm32f103/README.md](firmware/stm32f103/README.md).

### Simulator

`--simulate` (oder `BEND_SIMULATE=1` wie bisher) ersetzt die Maschine durch
eine Physik-Simulation, die echte A/B-Encodersignale erzeugt – mit
Seitenleiste für Wangengeschwindigkeit, Anschlagposition, Fern-START/-STOPP
und Fehlerinjektion (verlorene Flanken, klemmender Encoder, vertauschte
Relais, blockierte Wange, eingefrorene Steuerschleife).

Aufbau des Repositorys
----------------------

| Pfad | Inhalt |
|---|---|
| `crates/bend-core` | `no_std`-Steuerkern: Einheiten, Ziffernblock (inkl. `CCCCC`), Einstellungsprüfung, x4-Quadratur-Decoder, 16→64-Bit-Zähler, Biegeablauf `BendSequencer` |
| `crates/bend-proto` | `no_std`-Protokoll Pi ↔ STM32: Nachrichten, postcard + COBS + CRC16, Protokollversion, Heartbeat |
| `crates/bend-api` | Schnittstelle aller Backends: `Machine`, `Cmd`, `Snapshot`, `MachineEvent` |
| `crates/bend-ctl` | Steuer-Runtime (generisch über `trait Io`), Seqlock-Zustandsabbild, Supervisor, Simulator `SimIo` |
| `crates/bend-io-linux` | Variante A: gpiocdev, epoll/timerfd/eventfd/signalfd, Echtzeit-Setup |
| `crates/bend-link` | Variante B, Pi-Seite: serielle Verbindung, Handshake, Heartbeat, Reconnect |
| `crates/bend-mcu` | Variante B, Entscheidungslogik der Firmware (am PC getestet) |
| `crates/bend-config` | `Settings.INI` kompatibel zu Pythons `configparser`, atomisches Speichern |
| `apps/bend-hmi` | Programm `bend-control`: Slint-GUI, Backend-Auswahl, systemd-Anbindung |
| `tools/enc-probe` | Inbetriebnahme: Flankenrate, illegale Übergänge, Lücken, Latenz |
| `firmware/stm32f103` | Firmware für den STM32F103C8T6 (embassy), eigenes Cargo-Projekt |
| `docs/verdrahtung.md` | Verdrahtungsplan für Variante A und B |
| `deploy/` | config.txt/cmdline.txt-Fragmente, systemd-Dienst, udev-Regel, `setup.sh` |
| `.github/workflows` | `ci.yml` (jeder Push), `release.yml` (.deb + Firmware bei Tag `v*`) |

Bauen und Testen am PC
----------------------

Voraussetzung: [Rust](https://rustup.rs) (stable; die Datei
`rust-toolchain.toml` wählt die Version und installiert die Targets
automatisch). Unter Linux zusätzlich die Entwicklungspakete für Slint:

```sh
sudo apt install libfontconfig1-dev libxkbcommon-dev libinput-dev libudev-dev \
                 libgbm-dev libdrm-dev libseat-dev libwayland-dev libx11-dev
```

```sh
git clone https://github.com/ReFlo/bend_control_rs
cd bend_control_rs

cargo run -p bend-hmi -- --simulate     # Oberfläche mit Simulator (Fenster 1280×800)
cargo test --workspace                  # alle Tests
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all --check
```

Weitere Möglichkeiten:

* `cargo test -p bend-core` – nur der Steuerkern (1:1-Port der Python-Tests).
* GPIO-Integrationstests gegen den Kernel-Simulator (Linux, root):
  `sudo modprobe gpio-sim` und
  `sudo -E "$(command -v cargo)" test -p bend-io-linux --test gpio_sim -- --ignored --test-threads=1`.
* Firmware: `cd firmware/stm32f103 && cargo build --release` (UART) bzw.
  `cargo build --release --no-default-features --features usb`.
* `sh deploy/test-deploy.sh` – testet `setup.sh` und `irq-tune.sh` gegen
  ein Schein-Dateisystem.

Kommandozeile von `bend-control`:

```
bend-control [--config PFAD] [--simulate | --backend gpio|mcu|sim]
             [--serial-port GERÄT] [--fullscreen] [--relays-off]
```

Pakete für den Raspberry Pi bauen
---------------------------------

Normalerweise baut GitHub Actions die Pakete (`.github/workflows/release.yml`):

* **Tag `v*` pushen** (z. B. `git tag v0.1.0 && git push origin v0.1.0`) →
  GitHub-Release mit
  * `bend-control_<version>_arm64.deb` – `bend-control` (Features `kms`,
    `-C target-cpu=cortex-a53`) und `enc-probe`, nativ auf einem
    arm64-Runner in einem `debian:trixie`-Container gebaut, damit glibc und
    Bibliotheken zu Raspberry Pi OS (trixie) passen; das Paket wird im
    Container testweise installiert, aktualisiert und entfernt;
  * `bend-fw-stm32f103-uart.elf/.bin` und `bend-fw-stm32f103-usb.elf/.bin`;
  * `SHA256SUMS`.
* **Manuell** (Actions → Release → „Run workflow“ oder
  `gh workflow run release.yml --ref main`): dieselben Dateien als
  Workflow-Artefakte, ohne Release.

Selbst bauen auf einem arm64-Linux mit Debian/Raspberry Pi OS trixie (auch
direkt auf einem Pi 4/5 mit ≥ 4 GB RAM; ein Pi 3B+ hat zu wenig Speicher
für den LTO-Build):

```sh
cargo install cargo-deb --locked
RUSTFLAGS="-C target-cpu=cortex-a53" \
  cargo build --release --locked -p bend-hmi -p enc-probe --no-default-features --features bend-hmi/kms
cargo deb -p bend-hmi --no-build        # -> target/debian/bend-control_*_arm64.deb
```

Inhalt des Pakets:

| Datei | Zweck |
|---|---|
| `/usr/bin/bend-control`, `/usr/bin/enc-probe` | Programme |
| `/usr/lib/systemd/system/bend-control.service` | Dienst (nicht automatisch aktiviert) |
| `/usr/lib/bend-control/irq-tune.sh` | GPIO-IRQ-Threads auf `SCHED_FIFO 90` (Variante A) |
| `/usr/lib/udev/rules.d/99-bend.rules` | `/dev/bend-mcu` für den STM32 per USB, Rechte |
| `/usr/share/bend-control/Settings.INI` | Standard-Einstellungen; `postinst` kopiert sie nach `/var/lib/bend-control/`, **nur wenn dort noch keine liegt** |
| `/usr/share/bend-control/deploy/` | `setup.sh`, config.txt/cmdline.txt-Fragmente, Watchdog-Drop-in |

`postinst` legt den Systembenutzer `bend` an (Gruppen `gpio`, `input`,
`video`, `render`, `dialout`). `dpkg --purge bend-control` löscht auch
`/var/lib/bend-control` (also die Anschlag-Offsets!) und den Benutzer.

Installation auf dem Raspberry Pi
---------------------------------

1. **Image:** Mit dem Raspberry Pi Imager **Raspberry Pi OS Lite (64-bit)**
   (trixie) auf die SD-Karte schreiben; im Imager Hostname, Benutzer, WLAN
   und SSH einrichten.
2. **System aktualisieren:**
   ```sh
   sudo apt update && sudo apt full-upgrade -y && sudo reboot
   ```
3. **Paket installieren** (aktuelle Version von der
   [Release-Seite](https://github.com/ReFlo/bend_control_rs/releases)):
   ```sh
   wget https://github.com/ReFlo/bend_control_rs/releases/download/v0.1.0/bend-control_0.1.0-1_arm64.deb
   sudo apt install ./bend-control_0.1.0-1_arm64.deb
   ```
4. **System einrichten** – `setup.sh` fragt jeden Schritt einzeln ab, legt
   Sicherungen an (`*.bend-backup-<zeit>`) und kann gefahrlos mehrfach
   laufen:
   ```sh
   # Variante A (nur Pi):
   sudo /usr/share/bend-control/deploy/setup.sh --variant a
   # Variante B mit UART-Verbindung bzw. USB:
   sudo /usr/share/bend-control/deploy/setup.sh --variant b --link uart
   sudo /usr/share/bend-control/deploy/setup.sh --variant b --link usb
   ```
   Was es tut:
   * `/boot/firmware/config.txt`: Block `# BEGIN bend-control … # END
     bend-control` aus [`deploy/config.txt.fragment`](deploy/config.txt.fragment)
     – KMS-Treiber, kein Startbild, Hardware-Watchdog, Relais-GPIOs ab dem
     Einschalten Low (`gpio=20,21=op,dl`), Fern-Eingänge mit Pull-up; dazu
     Variante A: UART aus (`enable_uart=0`, GPIO15 ist der Winkel-Encoder),
     Variante B: UART an GPIO14/15 (`enable_uart=1`, `dtoverlay=disable-bt`).
   * `/boot/firmware/cmdline.txt` ([Fragment](deploy/cmdline.txt.fragment)):
     serielle Konsole entfernen, `pinctrl_bcm2835.persist_gpio_outputs=n`,
     `consoleblank=0 quiet`; Variante A zusätzlich CPU 3 isolieren
     (`isolcpus=3 nohz_full=3 rcu_nocbs=3 irqaffinity=0-2`, abschaltbar
     mit `--no-rt`).
   * serielle Anmeldung (`serial-getty@ttyAMA0/ttyS0`) abschalten.
   * `/etc/systemd/system.conf.d/bend-watchdog.conf`:
     `RuntimeWatchdogSec=10s` (systemd füttert den Hardware-Watchdog).
   * `backend` (und für Variante B `serial_port`) in
     `/var/lib/bend-control/Settings.INI` eintragen. Läuft `bend-control`
     gerade, fragt `setup.sh`, ob der Dienst dafür gestoppt (und danach
     wieder gestartet) werden soll – sonst würde das laufende Programm die
     Änderung beim nächsten Speichern überschreiben; ohne Zustimmung bleibt
     die Datei unverändert.
5. **Neu starten:** `sudo reboot`.
6. **Inbetriebnahme** nach der Checkliste unten – mit dem Programm im
   Vordergrund oder mit `sudo systemctl start bend-control` und
   `journalctl -u bend-control -f`.
7. **Dienst dauerhaft aktivieren**, erst wenn die Checkliste erledigt ist:
   ```sh
   sudo systemctl enable --now bend-control
   ```

Der Dienst ([`deploy/bend-control.service`](deploy/bend-control.service)):
`Type=notify` mit `WatchdogSec=1s` (das Programm meldet sich nur, solange
die Steuerschleife lebt), `Restart=on-failure` (das Programm endet nur nach
einem angeforderten Stopp – `systemctl stop`, SIGTERM/SIGINT – mit Code 0;
fällt die Steuerschleife aus, z. B. durch einen GPIO-Fehler, endet es mit
einem Fehlercode und systemd startet es neu), läuft als Benutzer `bend`
mit `LimitRTPRIO=95`, `LimitMEMLOCK=infinity` und `CAP_SYS_NICE`/
`CAP_IPC_LOCK` für den Echtzeit-Thread, `SLINT_BACKEND=linuxkms-femtovg`
(ohne OpenGL: `sudo systemctl edit bend-control` →
`Environment=SLINT_BACKEND=linuxkms-software`), belegt tty1 statt einer
Login-Konsole, hebt nach dem Start die GPIO-IRQ-Threads an
(`ExecStartPost=irq-tune.sh` – die Threads gibt es erst, wenn das Programm
seine Leitungen angefordert hat) und schaltet nach **jedem** Ende – auch nach
`kill -9` oder Watchdog – die Relais noch einmal als root ab
(`ExecStopPost=bend-control --relays-off`).

SIGTERM/SIGINT werden bei allen Backends abgefangen: Variante A stoppt in
der Steuerschleife (Relais aus), Variante B und der Simulator senden STOPP,
beenden die Verbindung geordnet und speichern noch nicht gesicherte
Einstellungen (Sollwinkel, Anschlagwahl).

Lässt sich `Settings.INI` nicht lesen (Syntaxfehler, fehlender Pflichtwert,
keine Leserechte) oder startet die Maschine nicht (z. B. GPIO-Leitungen
belegt), zeigt die Oberfläche statt eines schwarzen Bildschirms eine
Störungsseite mit der Meldung (auch in `journalctl -u bend-control` und
`systemctl status bend-control`). Es läuft dann keine Steuerung, die Relais
werden nicht angefordert; nach der Fehlerbehebung `sudo systemctl restart
bend-control`.

Ohne Paket (z. B. Entwicklungsstand) lassen sich die Dateien aus `deploy/`
auch direkt verwenden: `sudo sh deploy/setup.sh …` installiert dann
zusätzlich die udev-Regel nach `/etc/udev/rules.d`.

Inbetriebnahme
--------------

Immer zuerst mit **abgeklemmtem bzw. drucklosem Antrieb**, NOT-HALT in
Reichweite. Den Dienst während der Messungen stoppen:
`sudo systemctl stop bend-control`.

**Verdrahtung und Fail-safe**

- [ ] Fest verdrahteter NOT-HALT und Endschalter schalten den Antrieb
      unabhängig von der Steuerung ab – geprüft.
- [ ] Verdrahtung nach [docs/verdrahtung.md](docs/verdrahtung.md);
      externe Pull-down-Widerstände (10 kΩ) an den Relaiseingängen
      (Variante A: GPIO20/21, Variante B: PB12/PB13), Relaiskarte aktiv High.
- [ ] **Relaispolarität:** Bei ausgeschaltetem Pi und während des Bootens
      sind beide Relais aus. `gpio=20,21=op,dl` (config.txt) aktiv? Mit
      `pinctrl get 20,21` prüfen: beide `op` und `lo`.
- [ ] **`persist_gpio_outputs`:**
      `cat /sys/module/pinctrl_bcm2835/parameters/persist_gpio_outputs`
      zeigt `N`. (Sonst bleiben die Relais nach einem Absturz an –
      `bend-control` warnt beim Start.)
- [ ] Richtung: „AUF“ hebt die Wange, „AB“ senkt sie (Relais einzeln über
      den Simulator-Ablauf bzw. kurz mit Antrieb im Tippbetrieb prüfen).
      Vertauscht → die Steuerung bricht mit „Falsche Bewegungsrichtung“ ab.

**Encoder** (Variante A mit `enc-probe`)

- [ ] `enc-probe 20` starten und die Wange bzw. den Anschlag von Hand
      bewegen: Zähler läuft in die richtige Richtung (sonst
      `angle_invert`/`length_invert = yes` in `Settings.INI`), **0 illegale
      Übergänge, 0 Lücken** bei normaler Geschwindigkeit.
- [ ] Spitzenrate notieren (`Spitze … Flanken/s`). Liegt sie beim schnellen
      Verschieben des Anschlags im Bereich von Lücken → Variante B
      einplanen bzw. langsamer verschieben (Verluste werden erkannt, der
      Anschlag muss dann neu genullt werden).
- [ ] Mit `enc-probe 20 --rt` (Echtzeit wie im Dienst) wiederholen und die
      Latenzverteilung prüfen: nahezu alles < 100 µs.
- [ ] Variante B: Zählrichtung und Status-LED (langsam blinken = Verbindung
      steht) prüfen, Ablauf siehe Firmware-README.

**Kalibrierung**

- [ ] Für die ersten Fahrten **kleines `max_angle`** (z. B. 30) in
      `/var/lib/bend-control/Settings.INI` eintragen.
- [ ] Wange in Grundstellung, Winkel nullen; Anschlag an bekannte Position,
      Anschlag nullen.
- [ ] 10°, 20°, 30° fahren und mit Winkelmesser nachmessen; falls nötig
      `angle_divisor` korrigieren (Counts pro Grad, x1 wie bisher), dann
      `tolerance` (Abschaltvorhalt) für den Nachlauf der Wange einstellen.
- [ ] Anschlagwege nachmessen, `length_divisor` bzw. `offset_0..3`
      korrigieren.
- [ ] `max_angle` auf den echten Wert setzen (bisher 120).

**Fail-safe-Übungen** (jede Übung bei laufender Aufwärtsbewegung, Relais
„AUF“ an):

- [ ] STOPP-Taste in der Oberfläche → Relais sofort aus, „Biegung gestoppt“.
      Die STOPP-Taste ist nie ausgegraut und auch auf der Einstellungsseite
      und in den Nullstellungs-Dialogen sichtbar (unten rechts); dort
      ebenfalls prüfen (Biegung per Fern-START starten, dann `CCCCC`:
      die Biegung läuft weiter, STOPP beendet sie).
- [ ] Einstellungsseite bzw. Nullstellungs-Dialog offen, Fern-START
      drücken → kein Relais zieht an, Meldung „Start abgelehnt:
      Einstellungen oder Dialog geöffnet“; nach „Fertig“ startet Fern-START
      wieder.
- [ ] Fern-STOPP → Relais sofort aus (Variante B: mit Oszilloskop
      Flanke → Relais messen).
- [ ] Fern-STOPP gedrückt halten, dann START in der Oberfläche und
      Fern-START → kein Relais zieht an, Meldung „STOPP ist gedrückt“.
- [ ] Während der Abwärtsbewegung STOPP und sofort wieder START → Relais
      „AUF“ zieht frühestens nach der Totzeit (`reverse_deadtime_ms`) an.
- [ ] `sudo kill -9 $(pidof bend-control)` → Relais fallen ab (Ausgänge
      werden freigegeben, Pull-downs; danach `ExecStopPost`), systemd startet
      den Dienst neu, Winkel ist **nicht** genullt.
- [ ] `sudo kill -STOP $(pidof bend-control)` (ganzer Prozess hängt,
      auch der Supervisor) → systemd-Watchdog nach 1 s, `SIGKILL` nach
      einer weiteren Sekunde (`TimeoutAbortSec`), Relais nach ≤ 2 s aus.
      (Hängt nur der Steuer-Thread, schaltet der Supervisor nach 50 ms ab.)
- [ ] Variante B: Verbindungskabel (UART bzw. USB) ziehen → Relais nach
      ≤ 200 ms aus, Meldung „Verbindung zur Steuerung verloren“, nach dem
      Wiederverbinden quittieren.
- [ ] Variante B: Pi herunterfahren / Stromlos → STM32 schaltet ab.
- [ ] Encoderstecker während einer Bewegung ziehen → „Biegewange bewegt
      sich nicht“ bzw. „Encoderfehler“, Relais aus.
- [ ] Erst wenn alles bestanden ist: `sudo systemctl enable --now bend-control`.

Settings.INI
------------

Die Datei bleibt kompatibel zur Python-Version (Abschnitt `[DEFAULT]`,
gleiche Schlüssel und Formate); eine vorhandene Datei kann unverändert
übernommen werden (`/var/lib/bend-control/Settings.INI`). Unbekannte
Schlüssel und weitere Abschnitte bleiben erhalten; gespeichert wird
atomisch (temporäre Datei + Umbenennen). Ungültige optionale Werte ergeben
eine Warnung in der Oberfläche und den sicheren Standardwert; fehlende
oder ungültige Pflichtwerte verhindern den Start. Fehlt die Datei, wird sie
mit Standardwerten angelegt.

| Schlüssel | Seit | Standard | Bedeutung |
|---|---|---|---|
| `offset_0` … `offset_3` | Python | – (Pflicht) | Offsets der vier Anschläge in mm |
| `max_angle` | Python | – (Pflicht, > 0) | Größter einstellbarer Winkel in ° |
| `set_angle` | Python | 0 | Zuletzt eingestellter Sollwinkel (wird gespeichert) |
| `stop_offset` | Python | 1 | Gewählter Anschlag 1…4 (wird gespeichert) |
| `length_divisor` | Python | 20 | Encoder-Counts pro mm (Anschlag, x1) |
| `angle`, `length` | Python (alt) | – | Werden nicht mehr verwendet, bleiben aber erhalten |
| `angle_divisor` | neu | 10 | Encoder-Counts pro Grad (Wange, x1) |
| `tolerance` | neu | 0.9 | Abschaltvorhalt in °: Relais „AUF“ aus bei Soll − Toleranz |
| `home_angle` | neu | 1.0 | Grundstellung erreicht unterhalb dieses Winkels (°) |
| `dwell_s` | neu | 1.0 | Verweilzeit oben in s |
| `stall_timeout_s` | neu | 1.0 | Zeit, in der die Wange `stall_min_angle` erreichen muss (s) |
| `stall_min_angle` | neu | 5.0 | Mindestweg gegen „Biegewange bewegt sich nicht“ (°) |
| `max_move_time_s` | neu | 30.0 | Höchstdauer einer Bewegung (s) |
| `reverse_deadtime_ms` | neu | 50 | Mindestzeit beider Relais aus vor jedem Richtungswechsel AUF ↔ AB (ms), auch bei einem Neustart direkt nach Stopp/Fehler/Fertig in der Abwärtsbewegung. **Untergrenze 50 ms**: kleinere Werte ergeben eine Warnung und den Standardwert; Steuerschleife und STM32 lehnen Parameter unter 50 ms ab |
| `angle_invert`, `length_invert` | neu | no | Zählrichtung umkehren (`yes`/`no`) |
| `backend` | neu | gpio | `gpio` (Variante A), `mcu` (Variante B), `sim` |
| `serial_port` | neu | /dev/ttyAMA0 | Schnittstelle zum STM32 (`/dev/bend-mcu` bei USB) |

Kommandozeile und Umgebung gehen vor: `--backend`, `--simulate` bzw.
`BEND_SIMULATE=1`, `--serial-port`.

Unterschiede zur Python-Version
-------------------------------

Bewusste, sicherheitsbezogene Verhaltensänderungen:

| Thema | Python | Rust |
|---|---|---|
| Start | auch ohne Nullen möglich | **nur wenn der Winkel genullt ist**, kein Fehler ansteht und Soll ≤ `max_angle` |
| Zählerstände | von `pigpio_encoder` still begrenzt (Winkel −3000…16000, Länge ≤ 300000 Counts) | **keine stille Begrenzung**: unplausibler Winkel → Fehler bzw. Start abgelehnt („Istwinkel unplausibel“) |
| Schrittverlust | unbemerkt | erkannt → „Encoderfehler – Winkel neu nullen“ (Winkel) bzw. Anschlag nicht mehr genullt |
| Fehlerergebnisse | Fertig, Gestoppt, Stillstand, Zeitüberschreitung | zusätzlich **Encoderfehler, Maximalwinkel überschritten, Falsche Bewegungsrichtung, Verbindung zur Steuerung verloren, Watchdog ausgelöst**; die vier letzten sind gespeichert und müssen mit „Quittieren“ bestätigt werden |
| STOPP | Glitch-Filter 100 µs, dann Callback | **ohne Entprellung**: erste Flanke → Relais aus (Variante B im Interrupt); solange STOPP gedrückt ist, wird jeder Start abgelehnt („STOPP ist gedrückt“) und eine laufende Biegung gestoppt |
| Fern-START | Glitch-Filter 300 µs, dann Callback | 300 µs Nachprüfung ab der Flanke (gleiche Störfestigkeit), Start mit dem gespeicherten Sollwinkel; **gesperrt, solange Einstellungsseite oder Nullstellungs-Dialog offen ist** |
| Anzeige Länge | Änderungen < 0,1 mm gegenüber dem zuletzt angezeigten Wert werden nicht neu gezeichnet (nach langsamer Anfahrt konnte z. B. 99,9 statt 100,0 stehen bleiben) | Länge und Winkel zeigen den aktuellen, auf 0,1 gerundeten Wert; neu gezeichnet wird nur, wenn sich der angezeigte Text ändert. Die Länge hat an der Rundungsgrenze eine Hysterese von einem Encoderschritt (0,0125 mm bei `length_divisor = 20`), damit ein genau auf der Grenze stehender Anschlag bei Vibration nicht flackert |
| Relais | zwei unabhängige Ausgänge | Typ `Relays {Off, Up, Down}`: beide gleichzeitig unmöglich, ≥ 50 ms Totzeit vor jedem Richtungswechsel (auch AB → Neustart AUF) |
| Absturz / Hänger | Relais bleiben im letzten Zustand | Supervisor (50 ms), systemd-Watchdog (1 s), Panic-Hook, `--relays-off` nach jedem Ende, Hardware-Watchdog |
| Einstellungen | direktes Überschreiben | atomisches Speichern, entprellt |

Unverändert: Bedienoberfläche (Bilder und Anordnung der Python-Version),
Ziffernblock und `CCCCC` für die Einstellungsseite, Init-Dialoge (erst
Winkel, dann Anschlag nullen; neu: sie öffnen sich erneut, wenn die Nullung
verloren geht oder abgelehnt wurde), Pinbelegung von Variante A, die Divisoren
in `Settings.INI` (x1-Werte – die Kalibrierung bleibt gültig, intern wird
x4 gezählt).

Sicherheit
----------

* **Die Software ersetzt keinen NOT-HALT.** STOPP-Taste und Fern-STOPP sind
  Betriebsfunktionen (Stopp-Kategorie 0 durch Abschalten der Relais), aber
  keine Not-Halt-Einrichtung nach **DIN EN ISO 13850**: Raspberry Pi,
  Linux, STM32 und diese Software sind nicht als sicherheitsbezogene
  Steuerungsteile nach **DIN EN ISO 13849-1** entwickelt oder bewertet.
* Erforderlich sind ein **fest verdrahteter NOT-HALT** (zwangsöffnend, wirkt
  direkt auf die Energiezufuhr des Antriebs bzw. die Ventile) und
  **Endschalter** für die Endlagen der Wange, die ebenfalls unabhängig von
  der Steuerung abschalten.
* Relaistreiber mit externen Pull-down-Widerständen, sodass Reset, Booten,
  Absturz oder ein offener Ausgang immer „Relais aus“ bedeuten.
* Die Fail-safe-Funktionen dieser Software (Supervisor, Watchdogs,
  Verbindungsüberwachung, Plausibilitätsprüfungen) verringern das Risiko
  von Fehlbewegungen, sind aber kein Ersatz für die oben genannten
  Maßnahmen. Die Verantwortung für die sichere Gestaltung der Maschine
  (Risikobeurteilung nach DIN EN ISO 12100) liegt beim Betreiber.
* Bekannte Grenzen: Variante A erkennt Schrittverluste nur (s. o.); die
  Software wurde bisher nur am PC, im Simulator und gegen den
  Kernel-GPIO-Simulator getestet – die Tests am Gerät stehen in der
  [Checkliste](#inbetriebnahme).

Lizenz
------

GPL-3.0-or-later, siehe [LICENSE](LICENSE). Die Oberfläche verwendet
[Slint](https://slint.dev), das für eingebettete Geräte unter der GPLv3
(oder einer kommerziellen Lizenz) verwendet werden darf; daher steht das
ganze Projekt unter der GPL.
