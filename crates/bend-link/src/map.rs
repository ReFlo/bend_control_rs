//! Pure mappings between the `bend-api` view and the wire protocol.

use bend_api::{Backend, Cmd, MachineParams, PhaseKind, Snapshot};
use bend_proto::{HostMsg, LinkParams, Status};

/// Machine parameters as sent to the MCU.
pub fn link_params(p: &MachineParams) -> LinkParams {
    LinkParams {
        seq: p.seq,
        angle_invert: p.angle_invert,
        length_invert: p.length_invert,
    }
}

/// The protocol message for `cmd`. [`Cmd::Start`] carries the stored
/// `target`; without one there is nothing to start (`None`).
pub fn host_msg(cmd: Cmd, target: Option<i64>) -> Option<HostMsg> {
    Some(match cmd {
        Cmd::SetParams(p) => HostMsg::SetParams(link_params(&p)),
        Cmd::SetTarget(t) => HostMsg::SetTarget { target: t },
        Cmd::Start => HostMsg::Start { target: target? },
        Cmd::Stop => HostMsg::Stop,
        Cmd::ZeroAngle => HostMsg::ZeroAngle,
        Cmd::ZeroLength => HostMsg::ZeroLength,
        Cmd::Acknowledge => HostMsg::Acknowledge,
        Cmd::InhibitStart(on) => HostMsg::InhibitStart { on },
    })
}

/// Copies the MCU state of `st` into `snap`, including the start inhibit
/// the MCU actually holds. Host-side fields (`target`, `link_ok`,
/// `max_latency_us`, `firmware`, `seq`) are left alone; the MCU counts in
/// hardware, so no edges are ever lost (`lost_edges_* = 0`).
pub fn apply_status(snap: &mut Snapshot, st: &Status) {
    snap.backend = Some(Backend::Mcu);
    snap.angle = st.angle;
    snap.length = st.length;
    snap.relays = st.relays;
    snap.phase = PhaseKind::from_code(st.phase);
    snap.angle_zeroed = st.angle_zeroed;
    snap.length_zeroed = st.length_zeroed;
    snap.fault = st.fault;
    snap.last_result = st.last_result;
    snap.remote_start = st.remote_start;
    snap.remote_stop = st.remote_stop;
    snap.start_inhibited = st.start_inhibited;
    snap.lost_edges_angle = 0;
    snap.lost_edges_length = 0;
}

#[cfg(test)]
mod tests {
    use super::*;
    use bend_api::{BendResult, Relays};
    use bend_proto::SeqParams;

    fn params() -> MachineParams {
        MachineParams {
            seq: SeqParams {
                tolerance: 36,
                home: 40,
                dwell_us: 1_000_000,
                stall_timeout_us: 1_000_000,
                stall_min: 200,
                max_move_us: 30_000_000,
                reverse_deadtime_us: 50_000,
                max_angle: 4800,
                overtravel_margin: 200,
                wrong_direction_margin: 80,
                min_plausible: -1200,
            },
            angle_divisor: 10.0,
            length_divisor: 20.0,
            angle_invert: true,
            length_invert: false,
        }
    }

    #[test]
    fn params_keep_counts_and_inversion() {
        let lp = link_params(&params());
        assert_eq!(lp.seq, params().seq);
        assert!(lp.angle_invert);
        assert!(!lp.length_invert);
    }

    #[test]
    fn commands_map_one_to_one() {
        let t = Some(2236);
        assert_eq!(
            host_msg(Cmd::SetParams(params()), t),
            Some(HostMsg::SetParams(link_params(&params())))
        );
        assert_eq!(
            host_msg(Cmd::SetTarget(7), t),
            Some(HostMsg::SetTarget { target: 7 })
        );
        assert_eq!(
            host_msg(Cmd::Start, t),
            Some(HostMsg::Start { target: 2236 })
        );
        assert_eq!(host_msg(Cmd::Start, None), None);
        assert_eq!(host_msg(Cmd::Stop, None), Some(HostMsg::Stop));
        assert_eq!(host_msg(Cmd::ZeroAngle, t), Some(HostMsg::ZeroAngle));
        assert_eq!(host_msg(Cmd::ZeroLength, t), Some(HostMsg::ZeroLength));
        assert_eq!(host_msg(Cmd::Acknowledge, t), Some(HostMsg::Acknowledge));
        assert_eq!(
            host_msg(Cmd::InhibitStart(true), None),
            Some(HostMsg::InhibitStart { on: true })
        );
        assert_eq!(
            host_msg(Cmd::InhibitStart(false), t),
            Some(HostMsg::InhibitStart { on: false })
        );
    }

    #[test]
    fn status_fills_the_snapshot() {
        let st = Status {
            seq: 9,
            uptime_us: 123,
            angle: -17,
            length: 4711,
            relays: Relays::Down,
            phase: 3,
            angle_zeroed: true,
            length_zeroed: true,
            params_set: true,
            fault: Some(BendResult::Overtravel),
            last_result: Some(BendResult::Stall),
            remote_start: true,
            remote_stop: false,
            rx_errors: 2,
            start_inhibited: false,
        };
        let mut snap = Snapshot {
            target: 99,
            start_inhibited: true,
            link_ok: true,
            max_latency_us: 5000,
            lost_edges_angle: 3,
            ..Snapshot::default()
        };
        apply_status(&mut snap, &st);
        assert_eq!(snap.backend, Some(Backend::Mcu));
        assert_eq!(snap.angle, -17);
        assert_eq!(snap.length, 4711);
        assert_eq!(snap.relays, Relays::Down);
        assert_eq!(snap.phase, PhaseKind::MovingDown);
        assert!(snap.angle_zeroed && snap.length_zeroed);
        assert_eq!(snap.fault, Some(BendResult::Overtravel));
        assert_eq!(snap.last_result, Some(BendResult::Stall));
        assert!(snap.remote_start && !snap.remote_stop);
        assert_eq!(snap.lost_edges_angle, 0);
        // The inhibit the MCU holds, not the one the host requested.
        assert!(!snap.start_inhibited);
        // Host-side fields untouched.
        assert_eq!(snap.target, 99);
        assert!(snap.link_ok);
        assert_eq!(snap.max_latency_us, 5000);
    }
}
