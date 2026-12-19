#!/bin/sh
# setup.sh - richtet einen Raspberry Pi (Raspberry Pi OS Lite 64-bit) für
# bend-control ein. Jeder Schritt wird vorher abgefragt; mehrfaches
# Ausführen ändert nichts mehr (idempotent). Geänderte Dateien werden vorher
# als <datei>.bend-backup-<zeit> gesichert.
#
# Aufruf (als root):
#   sudo ./setup.sh [--variant a|b] [--link uart|usb] [--rt | --no-rt]
#                   [--deb PAKET.deb] [--enable] [--yes]
#                   [--root VERZ] [--no-systemctl]
#
#   --variant a   nur Raspberry Pi, Encoder/Relais am Pi (Standard)
#   --variant b   Raspberry Pi + STM32F103 (Encoder/Relais am STM32)
#   --link        Variante B: Verbindung zum STM32 über UART (Standard,
#                 /dev/ttyAMA0) oder USB (/dev/bend-mcu)
#   --rt/--no-rt  CPU 3 für den Steuer-Thread isolieren (Standard: ja bei
#                 Variante A, nein bei Variante B)
#   --deb         dieses bend-control-Paket zuerst installieren
#   --enable      Dienst am Ende aktivieren und starten (erst nach der
#                 Inbetriebnahme!)
#   --yes         alle Fragen mit "ja" beantworten
#   --root        anderes Wurzelverzeichnis (Tests, SD-Karte am PC);
#                 dann werden apt/systemctl/udevadm nicht aufgerufen
#   --no-systemctl  systemctl/udevadm nicht aufrufen
set -eu

variant=a
link=uart
rt=
deb=
enable=0
yes=0
root=/
use_systemctl=1

die() { echo "setup: $*" >&2; exit 1; }

while [ $# -gt 0 ]; do
    case "$1" in
        --variant) variant=$(printf '%s' "${2:-}" | tr 'AB' 'ab'); shift 2 ;;
        --link) link=${2:-}; shift 2 ;;
        --rt) rt=1; shift ;;
        --no-rt) rt=0; shift ;;
        --deb) deb=${2:-}; shift 2 ;;
        --enable) enable=1; shift ;;
        --yes|-y) yes=1; shift ;;
        --root) root=${2:-}; shift 2 ;;
        --no-systemctl) use_systemctl=0; shift ;;
        -h|--help) sed -n '2,27p' "$0"; exit 0 ;;
        *) die "unbekannte Option: $1 (siehe --help)" ;;
    esac
done

case "$variant" in a|b) ;; *) die "--variant muss a oder b sein" ;; esac
case "$link" in uart|usb) ;; *) die "--link muss uart oder usb sein" ;; esac
if [ -z "$rt" ]; then
    if [ "$variant" = a ]; then rt=1; else rt=0; fi
fi
[ -d "$root" ] || die "Wurzelverzeichnis $root gibt es nicht"
root=$(cd "$root" && pwd)
if [ "$root" = / ]; then
    [ "$(id -u)" -eq 0 ] || die "bitte als root ausführen (sudo $0 ...)"
    prefix=
else
    prefix=$root
    use_systemctl=0
fi

# Deploy files: next to this script (repository) or from the package.
here=$(cd "$(dirname "$0")" && pwd)
if [ -f "$here/config.txt.fragment" ]; then
    deploy=$here
elif [ -f "$prefix/usr/share/bend-control/deploy/config.txt.fragment" ]; then
    deploy=$prefix/usr/share/bend-control/deploy
else
    die "deploy-Dateien (config.txt.fragment) nicht gefunden"
fi

stamp=$(date +%Y%m%d-%H%M%S)
changes=0

confirm() {
    if [ "$yes" -eq 1 ]; then
        echo "$1 [j/N] j"
        return 0
    fi
    if [ ! -t 0 ] && [ ! -r /dev/tty ]; then
        echo "$1 [j/N] (keine Eingabe möglich) -> nein"
        return 1
    fi
    printf '%s [j/N] ' "$1"
    read -r answer </dev/tty || answer=
    case "$answer" in j|J|ja|Ja|JA|y|Y|yes) return 0 ;; *) return 1 ;; esac
}

# Writes $2 (a file with the new contents) to $1 if it differs; backup first.
replace_file() {
    target=$1
    new=$2
    if [ -f "$target" ] && cmp -s "$target" "$new"; then
        echo "  unverändert: $target"
        rm -f "$new"
        return 0
    fi
    if [ -f "$target" ]; then
        cp -p "$target" "$target.bend-backup-$stamp"
        echo "  Sicherung: $target.bend-backup-$stamp"
        # Keep owner and mode of the original.
        cat "$new" >"$target"
        rm -f "$new"
    else
        mkdir -p "$(dirname "$target")"
        mv "$new" "$target"
        chmod 0644 "$target"
    fi
    echo "  geschrieben: $target"
    changes=$((changes + 1))
}

# Prints section $2 ("# === $2 ===") of fragment file $1.
section() {
    awk -v want="$2" '
        /^# === .* ===$/ { cur = $0; sub(/^# === /, "", cur); sub(/ ===$/, "", cur); next }
        cur == want { print }' "$1"
}

# --------------------------------------------------------------------------
echo "bend-control einrichten: Variante $(echo "$variant" | tr ab AB)$( [ "$variant" = b ] && echo " ($link)"), Echtzeit-CPU: $( [ "$rt" -eq 1 ] && echo ja || echo nein), Wurzel: $root"

# 1. Paket ------------------------------------------------------------------
if [ -n "$deb" ]; then
    [ -f "$deb" ] || die "Paket $deb nicht gefunden"
    if [ -n "$prefix" ]; then
        echo "1. Paket: übersprungen (--root)"
    elif confirm "1. Paket $deb installieren (apt-get install)?"; then
        case "$deb" in /*) ;; *) deb=./$deb ;; esac
        apt-get install -y "$deb"
        changes=$((changes + 1))
    fi
else
    echo "1. Paket: kein --deb angegeben, übersprungen"
fi

# 2. config.txt -------------------------------------------------------------
boot=$prefix/boot/firmware
[ -d "$boot" ] || boot=$prefix/boot
config=$boot/config.txt
if [ ! -f "$config" ]; then
    echo "2. config.txt: $config nicht gefunden, übersprungen"
elif confirm "2. $config ergänzen (KMS, Watchdog, GPIO-Startzustand, UART Variante $(echo "$variant" | tr ab AB))?"; then
    if [ "$variant" = a ]; then vsec="Variante A"; else vsec="Variante B"; fi
    tmp_block=$(mktemp)
    tmp_out=$(mktemp)
    tmp_new=$(mktemp)
    {
        echo "# BEGIN bend-control ($vsec) - von setup.sh verwaltet, nicht von Hand ändern"
        section "$deploy/config.txt.fragment" "gemeinsam"
        section "$deploy/config.txt.fragment" "$vsec"
        echo "# END bend-control"
    } >"$tmp_block"
    # Everything outside an earlier bend-control block, trailing blank
    # lines removed.
    awk '
        /^# BEGIN bend-control/ { skip = 1; next }
        /^# END bend-control/ { skip = 0; next }
        !skip { lines[++n] = $0 }
        END {
            while (n > 0 && lines[n] ~ /^[ \t]*$/) n--
            for (i = 1; i <= n; i++) print lines[i]
        }' "$config" >"$tmp_out"
    # Settings that already appear verbatim outside the block (e.g. the
    # stock dtoverlay=vc4-kms-v3d) are not repeated; [filters] always stay.
    {
        cat "$tmp_out"
        [ -s "$tmp_out" ] && echo
        awk 'NR == FNR { if ($0 !~ /^[ \t]*(#|\[|$)/) seen[$0] = 1; next }
             $0 ~ /^[ \t]*(#|\[|$)/ || !($0 in seen)' "$tmp_out" "$tmp_block"
    } >"$tmp_new"
    rm -f "$tmp_block" "$tmp_out"
    replace_file "$config" "$tmp_new"
fi

# 3. cmdline.txt ------------------------------------------------------------
cmdline=$boot/cmdline.txt
if [ ! -f "$cmdline" ]; then
    echo "3. cmdline.txt: $cmdline nicht gefunden, übersprungen"
elif confirm "3. $cmdline anpassen (serielle Konsole entfernen, persist_gpio_outputs=n$( [ "$rt" -eq 1 ] && echo ", isolcpus=3"))?"; then
    add=$(section "$deploy/cmdline.txt.fragment" "immer" | grep -v '^[[:space:]]*\(#\|$\)' || true)
    rtparams=$(section "$deploy/cmdline.txt.fragment" "optional: Echtzeit (Variante A)" | grep -v '^[[:space:]]*\(#\|$\)' || true)
    if [ "$rt" -eq 1 ]; then add="$add $rtparams"; drop=; else drop=$rtparams; fi
    tmp_new=$(mktemp)
    head -n 1 "$cmdline" | awk -v add="$add" -v drop="$drop" '
        function key(t) { sub(/=.*/, "", t); return t }
        {
            na = split(add, a, /[ \t\n]+/)
            nd = split(drop, d, /[ \t\n]+/)
            for (i = 1; i <= na; i++) if (a[i] != "") addkey[key(a[i])] = 1
            for (i = 1; i <= nd; i++) if (d[i] != "") dropkey[key(d[i])] = 1
            out = ""
            for (i = 1; i <= NF; i++) {
                t = $i
                if (t ~ /^console=(serial0|ttyAMA0|ttyS0),/) continue
                if (key(t) in addkey || key(t) in dropkey) continue
                out = out (out == "" ? "" : " ") t
            }
            for (i = 1; i <= na; i++) if (a[i] != "") out = out (out == "" ? "" : " ") a[i]
            print out
        }' >"$tmp_new"
    [ -s "$tmp_new" ] || die "cmdline.txt wäre leer - abgebrochen"
    replace_file "$cmdline" "$tmp_new"
fi

# 4. Serielle Anmeldung -----------------------------------------------------
if [ "$use_systemctl" -eq 1 ]; then
    if confirm "4. Serielle Anmeldung (serial-getty auf ttyAMA0/ttyS0) abschalten?"; then
        for unit in serial-getty@ttyAMA0.service serial-getty@ttyS0.service serial-getty@serial0.service; do
            if systemctl is-enabled --quiet "$unit" 2>/dev/null || systemctl is-active --quiet "$unit" 2>/dev/null; then
                systemctl disable --now "$unit" && changes=$((changes + 1))
                echo "  abgeschaltet: $unit"
            fi
        done
    fi
else
    echo "4. Serielle Anmeldung: übersprungen (ohne systemctl)"
fi

# 5. Hardware-Watchdog durch systemd -------------------------------------------
if confirm "5. systemd soll den Hardware-Watchdog füttern (RuntimeWatchdogSec=10s)?"; then
    tmp_new=$(mktemp)
    cat "$deploy/system.conf.d/bend-watchdog.conf" >"$tmp_new"
    replace_file "$prefix/etc/systemd/system.conf.d/bend-watchdog.conf" "$tmp_new"
fi

# 6. udev-Regel (nur ohne Paket) ------------------------------------------------
if [ -f "$prefix/usr/lib/udev/rules.d/99-bend.rules" ] || [ -f "$prefix/lib/udev/rules.d/99-bend.rules" ]; then
    echo "6. udev-Regel: vom Paket installiert"
elif confirm "6. udev-Regel 99-bend.rules nach /etc/udev/rules.d installieren?"; then
    tmp_new=$(mktemp)
    cat "$deploy/99-bend.rules" >"$tmp_new"
    replace_file "$prefix/etc/udev/rules.d/99-bend.rules" "$tmp_new"
    if [ "$use_systemctl" -eq 1 ]; then
        udevadm control --reload-rules || true
        udevadm trigger --subsystem-match=tty --subsystem-match=gpio || true
    fi
fi

# 7. Settings.INI: Backend --------------------------------------------------
ini=$prefix/var/lib/bend-control/Settings.INI
if [ "$variant" = a ]; then
    want_backend=gpio
    want_port=
elif [ "$link" = usb ]; then
    want_backend=mcu
    want_port=/dev/bend-mcu
else
    want_backend=mcu
    want_port=/dev/ttyAMA0
fi
if [ ! -f "$ini" ]; then
    echo "7. Settings.INI: $ini nicht gefunden (wird vom Paket angelegt), übersprungen"
elif confirm "7. In $ini backend = $want_backend$( [ -n "$want_port" ] && echo ", serial_port = $want_port") eintragen?"; then
    tmp_new=$(mktemp)
    # Set (or insert right after [DEFAULT]) the keys; other lines unchanged.
    awk -v b="$want_backend" -v p="$want_port" '
        # Inserted lines use the line ending of the file (CRLF in the
        # Python-era Settings.INI).
        function emit_missing() {
            if (!done_b) { print "backend = " b eol; done_b = 1 }
            if (p != "" && !done_p) { print "serial_port = " p eol; done_p = 1 }
        }
        NR == 1 { eol = ($0 ~ /\r$/) ? "\r" : "" }
        /^\[/ {
            if (in_default) emit_missing()
            in_default = ($0 ~ /^\[DEFAULT\][ \t\r]*$/)
            seen_default = seen_default || in_default
            print; next
        }
        in_default && tolower($0) ~ /^[ \t]*backend[ \t]*[=:]/ { print "backend = " b eol; done_b = 1; next }
        in_default && p != "" && tolower($0) ~ /^[ \t]*serial_port[ \t]*[=:]/ { print "serial_port = " p eol; done_p = 1; next }
        { print }
        END {
            if (!seen_default) print "[DEFAULT]" eol
            if (in_default || !seen_default) emit_missing()
        }' "$ini" >"$tmp_new"
    # A running bend-control keeps the whole file in memory and rewrites it
    # on its next settings save, which would undo this change: stop it
    # first (and start it again afterwards) or leave the file alone.
    restart_service=0
    if [ "$use_systemctl" -eq 1 ] && ! cmp -s "$ini" "$tmp_new" \
        && systemctl is-active --quiet bend-control.service 2>/dev/null; then
        if confirm "   Dienst bend-control läuft und würde die Änderung beim nächsten Speichern überschreiben. Jetzt stoppen (danach wieder starten)?"; then
            systemctl stop bend-control.service
            restart_service=1
        else
            rm -f "$tmp_new"
            tmp_new=
            echo "  übersprungen: Dienst bend-control läuft - bitte zuerst stoppen (sudo systemctl stop bend-control) und setup.sh erneut ausführen"
        fi
    fi
    if [ -n "$tmp_new" ]; then
        replace_file "$ini" "$tmp_new"
    fi
    if [ "$restart_service" -eq 1 ]; then
        systemctl start bend-control.service
        echo "  Dienst bend-control wieder gestartet"
    fi
fi

# 8. Dienst -------------------------------------------------------------------
if [ "$use_systemctl" -eq 1 ] && [ "$enable" -eq 1 ]; then
    if confirm "8. Dienst bend-control jetzt aktivieren und starten?"; then
        systemctl daemon-reload
        if systemctl is-active --quiet bend-control.service 2>/dev/null; then
            # Already running: restart, so it reads the current settings.
            systemctl enable bend-control.service
            systemctl restart bend-control.service
        else
            systemctl enable --now bend-control.service
        fi
        changes=$((changes + 1))
    fi
else
    echo "8. Dienst: nicht aktiviert. Nach der Inbetriebnahme: sudo systemctl enable --now bend-control"
fi

echo
if [ "$changes" -gt 0 ]; then
    echo "Fertig: $changes Änderung(en). config.txt/cmdline.txt/Watchdog wirken erst nach einem Neustart (sudo reboot)."
else
    echo "Fertig: nichts geändert."
fi
