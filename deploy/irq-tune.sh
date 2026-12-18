#!/bin/sh
# irq-tune.sh - raise the GPIO edge IRQ threads of bend-control to
# SCHED_FIFO 90 (variant A).
#
# gpio-cdev requests one threaded IRQ per watched line; its kernel thread is
# named "irq/<N>-<consumer>" (truncated to 15 characters) and by default runs
# at SCHED_FIFO 50. It timestamps nothing (the hard IRQ does) but reads the
# line level and queues the event, so it must win against everything except
# the hard IRQ: FIFO 90 > control thread (FIFO 80).
#
# The threads exist only while bend-control holds its lines, so this runs
# from ExecStartPost (after READY=1). Without matching IRQs (variant B,
# simulator) it prints a note and exits 0.
#
# Usage: irq-tune.sh [--consumer NAME] [--priority N] [--wait SECONDS]
#                    [--proc DIR] [--dry-run]
set -eu

consumer=bend-control
priority=90
wait_s=3
proc=/proc
dry_run=0

while [ $# -gt 0 ]; do
    case "$1" in
        --consumer) consumer=$2; shift 2 ;;
        --priority) priority=$2; shift 2 ;;
        --wait) wait_s=$2; shift 2 ;;
        --proc) proc=$2; shift 2 ;;
        --dry-run) dry_run=1; shift ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "irq-tune: unbekannte Option $1" >&2; exit 2 ;;
    esac
done

case "$priority" in
    ''|*[!0-9]*) echo "irq-tune: Priorität muss eine Zahl 1..99 sein" >&2; exit 2 ;;
esac
if [ "$priority" -lt 1 ] || [ "$priority" -gt 99 ]; then
    echo "irq-tune: Priorität muss eine Zahl 1..99 sein" >&2
    exit 2
fi

# IRQ numbers whose action list names the consumer, from /proc/interrupts.
irqs_of_consumer() {
    awk -v c="$consumer" '
        $1 ~ /^[0-9]+:$/ {
            for (i = 2; i <= NF; i++) if ($i == c) { sub(":", "", $1); print $1; break }
        }' "$proc/interrupts" 2>/dev/null || true
}

irqs=$(irqs_of_consumer)
waited=0
while [ -z "$irqs" ] && [ "$waited" -lt "$wait_s" ]; do
    sleep 1
    waited=$((waited + 1))
    irqs=$(irqs_of_consumer)
done

if [ -z "$irqs" ]; then
    echo "irq-tune: keine GPIO-Interrupts von '$consumer' gefunden (Variante B oder Simulator?) - nichts zu tun"
    exit 0
fi

tuned=0
failed=0
for irq in $irqs; do
    for comm_file in "$proc"/[0-9]*/comm; do
        [ -r "$comm_file" ] || continue
        comm=$(cat "$comm_file" 2>/dev/null) || continue
        case "$comm" in
            "irq/$irq-"*) ;;
            *) continue ;;
        esac
        pid=${comm_file%/comm}
        pid=${pid##*/}
        if [ "$dry_run" -eq 1 ]; then
            echo "irq-tune: würde $comm (PID $pid) auf SCHED_FIFO $priority setzen"
            tuned=$((tuned + 1))
        elif chrt -f -p "$priority" "$pid"; then
            echo "irq-tune: $comm (PID $pid) -> SCHED_FIFO $priority"
            tuned=$((tuned + 1))
        else
            echo "irq-tune: $comm (PID $pid) konnte nicht umgestellt werden" >&2
            failed=$((failed + 1))
        fi
    done
done

if [ "$tuned" -eq 0 ] && [ "$failed" -eq 0 ]; then
    echo "irq-tune: Interrupts $irqs gefunden, aber keine IRQ-Threads (Kernel ohne Threaded IRQs?)"
fi
[ "$failed" -eq 0 ]
