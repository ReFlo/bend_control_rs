#!/bin/sh
# Tests of setup.sh and irq-tune.sh against a fake root file system
# (run by CI; needs only POSIX sh, awk, coreutils).
# Variables are used inside the single-quoted check expressions:
# shellcheck disable=SC2034,SC2016
set -eu

here=$(cd "$(dirname "$0")" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
fails=0

ok() { echo "ok   - $1"; }
fail() { echo "FAIL - $1" >&2; fails=$((fails + 1)); }
check() { if eval "$2"; then ok "$1"; else fail "$1"; fi; }

root=$work/root
mkdir -p "$root/boot/firmware" "$root/var/lib/bend-control"
# Stock Raspberry Pi OS (trixie) files.
cat >"$root/boot/firmware/config.txt" <<'EOF'
# For more options and information see
# http://rptl.io/configtxt
dtparam=audio=on
camera_auto_detect=1
display_auto_detect=1
auto_initramfs=1
dtoverlay=vc4-kms-v3d
max_framebuffers=2
disable_fw_kms_setup=1
arm_64bit=1
disable_overscan=1
arm_boost=1

[cm4]
otg_mode=1

[all]
EOF
printf '%s\n' 'console=serial0,115200 console=tty1 root=PARTUUID=0a1b2c3d-02 rootfstype=ext4 fsck.repair=yes rootwait quiet consoleblank=600 cfg80211.ieee80211_regdom=DE' \
    >"$root/boot/firmware/cmdline.txt"
printf '[DEFAULT]\r\nset_angle = 85\r\nstop_offset = 4\r\noffset_0 = 68.0\r\nmax_angle = 120\r\n' \
    >"$root/var/lib/bend-control/Settings.INI"

run() { sh "$here/setup.sh" --root "$root" --yes "$@" >"$work/out.txt" 2>&1 || { cat "$work/out.txt"; return 1; }; }
sums() { cat "$root/boot/firmware/config.txt" "$root/boot/firmware/cmdline.txt" \
    "$root/var/lib/bend-control/Settings.INI" "$root/etc/systemd/system.conf.d/bend-watchdog.conf" \
    "$root/etc/udev/rules.d/99-bend.rules" | cksum; }
cfg=$root/boot/firmware/config.txt
cmd=$root/boot/firmware/cmdline.txt
ini=$root/var/lib/bend-control/Settings.INI

# --- variant A ---------------------------------------------------------------
check "setup.sh variant A runs" 'run --variant a'
check "config: one block" '[ "$(grep -c "^# BEGIN bend-control" "$cfg")" -eq 1 ] && grep -q "^# END bend-control" "$cfg"'
check "config: variant A UART off" 'grep -qx "enable_uart=0" "$cfg" && ! grep -qx "enable_uart=1" "$cfg"'
check "config: relays low at power-on" 'grep -qx "gpio=20,21=op,dl" "$cfg"'
check "config: watchdog, splash" 'grep -qx "dtparam=watchdog=on" "$cfg" && grep -qx "disable_splash=1" "$cfg"'
check "config: encoder pull-ups" 'grep -qx "gpio=13,15,18,19=ip,pu" "$cfg"'
check "config: stock vc4-kms-v3d not repeated" '[ "$(grep -cx "dtoverlay=vc4-kms-v3d" "$cfg")" -eq 1 ]'
check "config: block starts with [all]" 'sed -n "/^# BEGIN bend-control/{n;p;}" "$cfg" | grep -qx "\[all\]"'
check "config: stock content kept" 'grep -qx "otg_mode=1" "$cfg" && grep -qx "dtparam=audio=on" "$cfg"'
check "config: backup written" 'ls "$root/boot/firmware/" | grep -q "^config.txt.bend-backup-"'
check "cmdline: single line" '[ "$(wc -l <"$cmd")" -eq 1 ]'
check "cmdline: serial console removed" '! grep -q "console=serial0" "$cmd" && grep -q "console=tty1" "$cmd"'
check "cmdline: persist_gpio_outputs=n" 'grep -q "pinctrl_bcm2835.persist_gpio_outputs=n" "$cmd"'
check "cmdline: consoleblank replaced" 'grep -q "consoleblank=0" "$cmd" && ! grep -q "consoleblank=600" "$cmd"'
check "cmdline: quiet once" '[ "$(tr " " "\n" <"$cmd" | grep -cx quiet)" -eq 1 ]'
check "cmdline: root kept" 'grep -q "root=PARTUUID=0a1b2c3d-02" "$cmd" && grep -q "rootwait" "$cmd"'
check "cmdline: variant A isolates CPU 3" 'grep -q "isolcpus=3" "$cmd" && grep -q "nohz_full=3" "$cmd" && grep -q "irqaffinity=0-2" "$cmd"'
check "watchdog drop-in" 'grep -qx "RuntimeWatchdogSec=10s" "$root/etc/systemd/system.conf.d/bend-watchdog.conf"'
check "udev rule installed" 'grep -q "SYMLINK+=\"bend-mcu\"" "$root/etc/udev/rules.d/99-bend.rules"'
check "ini: backend gpio" 'tr -d "\r" <"$ini" | grep -qx "backend = gpio"'
check "ini: values kept" 'tr -d "\r" <"$ini" | grep -qx "set_angle = 85" && tr -d "\r" <"$ini" | grep -qx "max_angle = 120"'

before=$(sums)
check "setup.sh variant A again" 'run --variant a'
check "idempotent: nothing changed" '[ "$(sums)" = "$before" ] && grep -q "nichts geändert" "$work/out.txt"'

# --- switch to variant B over USB ---------------------------------------------
check "setup.sh variant B usb runs" 'run --variant b --link usb'
check "config: still one block" '[ "$(grep -c "^# BEGIN bend-control" "$cfg")" -eq 1 ]'
check "config: variant B UART on" 'grep -qx "enable_uart=1" "$cfg" && ! grep -qx "enable_uart=0" "$cfg"'
check "config: no encoder pins in B" '! grep -q "gpio=13,15,18,19" "$cfg"'
check "cmdline: RT params removed in B" '! grep -q "isolcpus" "$cmd" && ! grep -q "nohz_full" "$cmd"'
check "cmdline: persist param kept" 'grep -q "pinctrl_bcm2835.persist_gpio_outputs=n" "$cmd"'
check "ini: backend mcu, port bend-mcu" 'tr -d "\r" <"$ini" | grep -qx "backend = mcu" && tr -d "\r" <"$ini" | grep -qx "serial_port = /dev/bend-mcu"'
check "ini: CRLF kept on every line" '[ "$(grep -c "$(printf "\\r")\$" "$ini")" -eq "$(wc -l <"$ini")" ]'
check "ini: one backend key" '[ "$(grep -c "^backend" "$ini")" -eq 1 ]'
before=$(sums)
check "setup.sh variant B usb again" 'run --variant b --link usb'
check "idempotent B: nothing changed" '[ "$(sums)" = "$before" ]'
check "setup.sh variant B uart" 'run --variant b --link uart'
check "ini: port ttyAMA0" 'tr -d "\r" <"$ini" | grep -qx "serial_port = /dev/ttyAMA0" && [ "$(grep -c "^serial_port" "$ini")" -eq 1 ]'

# --- refusals -------------------------------------------------------------------
check "bad variant refused" '! sh "$here/setup.sh" --root "$root" --yes --variant c >/dev/null 2>&1'
check "bad link refused" '! sh "$here/setup.sh" --root "$root" --yes --variant b --link can >/dev/null 2>&1'
check "without --yes and no input: nothing changes" '
    before=$(sums)
    sh "$here/setup.sh" --root "$root" --variant a </dev/null >/dev/null 2>&1 || true
    [ "$(sums)" = "$before" ]'

# --- irq-tune.sh ------------------------------------------------------------------
proc=$work/proc
mkdir -p "$proc/101" "$proc/102" "$proc/103" "$proc/104"
cat >"$proc/interrupts" <<'EOF'
           CPU0       CPU1       CPU2       CPU3
 56:       1234          0          0          0  pinctrl-bcm2835  15 Edge      bend-control
 57:        999          0          0          0  pinctrl-bcm2835  18 Edge      bend-control
 60:         10          0          0          0  pinctrl-bcm2835  23 Edge      other-app
IPI0:         0          0          0          0  CPU wakeup interrupts
EOF
echo "irq/56-bend-con" >"$proc/101/comm"
echo "irq/57-bend-con" >"$proc/102/comm"
echo "irq/60-other-ap" >"$proc/103/comm"
echo "bend-control" >"$proc/104/comm"
out=$(sh "$here/irq-tune.sh" --proc "$proc" --dry-run --wait 0)
check "irq-tune: both bend-control IRQ threads" 'echo "$out" | grep -q "PID 101" && echo "$out" | grep -q "PID 102"'
check "irq-tune: other IRQs and processes untouched" '! echo "$out" | grep -q "PID 103" && ! echo "$out" | grep -q "PID 104"'
check "irq-tune: priority 90" 'echo "$out" | grep -q "SCHED_FIFO 90"'
printf '           CPU0\n IPI0: 0 x\n' >"$proc/interrupts"
check "irq-tune: nothing to do exits 0" 'sh "$here/irq-tune.sh" --proc "$proc" --wait 0 | grep -q "nichts zu tun"'
check "irq-tune: bad priority refused" '! sh "$here/irq-tune.sh" --proc "$proc" --priority 100 >/dev/null 2>&1'

if [ "$fails" -gt 0 ]; then
    echo "$fails Test(s) fehlgeschlagen" >&2
    exit 1
fi
echo "alle Tests bestanden"
