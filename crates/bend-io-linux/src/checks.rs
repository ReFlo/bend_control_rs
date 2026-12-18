//! Start-up plausibility checks of the Pi configuration (pure parts).
//!
//! The Linux module reads the files and calls these functions; they are
//! kept platform independent so they are tested on every CI host.

use crate::pins::{PinConfig, Role};

/// Kernel module parameter: whether BCM2835 GPIO outputs keep their level
/// when the line is released (Raspberry Pi kernels; default `Y`).
pub const PERSIST_OUTPUTS_PARAM: &str =
    "/sys/module/pinctrl_bcm2835/parameters/persist_gpio_outputs";

/// Kernel command line.
pub const CMDLINE: &str = "/proc/cmdline";

/// GPIO lines of the primary UART on the 40-pin header (TXD, RXD).
pub const UART_LINES: [u32; 2] = [14, 15];

/// Warning if released outputs keep their level (`value` is the content of
/// [`PERSIST_OUTPUTS_PARAM`]). With `Y` a relay that was on when the
/// program died stays on until somebody writes the line again; the plan
/// requires `pinctrl_bcm2835.persist_gpio_outputs=n` plus external
/// pull-downs.
pub fn persist_outputs_warning(value: &str) -> Option<String> {
    let v = value.trim();
    if v.eq_ignore_ascii_case("y") || v == "1" {
        Some(
            "Kernelparameter pinctrl_bcm2835.persist_gpio_outputs=Y: GPIO-Ausgänge behalten \
             nach Programmende ihren Pegel, ein Relais kann eingeschaltet bleiben. \
             In cmdline.txt 'pinctrl_bcm2835.persist_gpio_outputs=n' setzen und externe \
             Pull-down-Widerstände vorsehen."
                .to_owned(),
        )
    } else {
        None
    }
}

/// Whether the kernel command line puts a console on the primary UART.
pub fn serial_console_enabled(cmdline: &str) -> bool {
    cmdline.split_whitespace().any(|tok| {
        tok.strip_prefix("console=").is_some_and(|dev| {
            let dev = dev.split(',').next().unwrap_or("");
            matches!(dev, "serial0" | "ttyAMA0" | "ttyS0")
        })
    })
}

/// Warning if a line of `pins` is one of the UART lines while a serial
/// console is configured (the console would fight the encoder for the
/// pin, e.g. angle encoder A on GPIO15 = RXD).
pub fn serial_console_warning(cmdline: &str, pins: &PinConfig) -> Option<String> {
    if !serial_console_enabled(cmdline) {
        return None;
    }
    let used: Vec<(Role, u32)> = pins
        .roles()
        .into_iter()
        .filter(|(_, l)| UART_LINES.contains(l))
        .collect();
    if used.is_empty() {
        return None;
    }
    let list = used
        .iter()
        .map(|(r, l)| format!("GPIO{l} ({r})"))
        .collect::<Vec<_>>()
        .join(", ");
    Some(format!(
        "Serielle Konsole auf der UART aktiv, die Leitungen {list} sind aber belegt. \
         'console=serial0,…' aus cmdline.txt entfernen und die serielle Konsole in \
         raspi-config abschalten."
    ))
}

/// Message for a line that another consumer already holds.
pub fn line_busy_message(role: Role, line: u32, consumer: &str) -> String {
    let who = if consumer.is_empty() {
        "einem anderen Treiber".to_owned()
    } else {
        format!("'{consumer}'")
    };
    let hint = if UART_LINES.contains(&line) {
        " (serielle Konsole / UART? In config.txt und cmdline.txt abschalten.)"
    } else {
        ""
    };
    format!("GPIO{line} ({role}) wird bereits von {who} verwendet{hint}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn persist_parameter() {
        assert!(persist_outputs_warning("Y\n").is_some());
        assert!(persist_outputs_warning("y").is_some());
        assert!(persist_outputs_warning("1").is_some());
        assert!(persist_outputs_warning("N\n").is_none());
        assert!(persist_outputs_warning("").is_none());
    }

    #[test]
    fn serial_console_detection() {
        let pi = "coherent_pool=1M 8250.nr_uarts=1 console=serial0,115200 console=tty1 \
                  root=PARTUUID=abc rootfstype=ext4 fsck.repair=yes rootwait";
        assert!(serial_console_enabled(pi));
        assert!(serial_console_enabled("console=ttyAMA0,115200"));
        assert!(serial_console_enabled("console=ttyS0"));
        assert!(!serial_console_enabled("console=tty1 root=/dev/mmcblk0p2"));
        assert!(!serial_console_enabled("xconsole=serial0"));
    }

    #[test]
    fn serial_console_conflicts_with_angle_encoder() {
        let pins = PinConfig::default();
        let w = serial_console_warning("console=serial0,115200 console=tty1", &pins)
            .expect("GPIO15 is angle A");
        assert!(w.contains("GPIO15 (Winkelgeber A)"), "{w}");
        assert!(serial_console_warning("console=tty1", &pins).is_none());
        let moved = PinConfig {
            angle_a: 16,
            ..PinConfig::default()
        };
        assert!(serial_console_warning("console=serial0,115200", &moved).is_none());
    }

    #[test]
    fn busy_message() {
        assert_eq!(
            line_busy_message(Role::RelayUp, 20, "gpio-fan"),
            "GPIO20 (Relais AUF) wird bereits von 'gpio-fan' verwendet"
        );
        let m = line_busy_message(Role::AngleA, 15, "");
        assert!(m.starts_with("GPIO15 (Winkelgeber A) wird bereits von einem anderen Treiber"));
        assert!(m.contains("serielle Konsole"));
    }
}
