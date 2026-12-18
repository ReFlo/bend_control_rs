//! The control loop does not allocate after warm-up: every iteration runs
//! with a counting global allocator armed for the current thread.

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};

use bend_api::Cmd;
use bend_core::BendResult;
use bend_ctl::{Axis, CtlEvent};
use common::{CPD, Rig};

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    // `const` initialiser and no destructor: safe to use inside the
    // allocator (no lazy registration that could allocate).
    static TRACK: Cell<bool> = const { Cell::new(false) };
}

fn count() {
    if TRACK.try_with(Cell::get).unwrap_or(false) {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
    }
}

struct Counting;

// SAFETY: every method forwards unchanged to the system allocator; the
// only addition is an atomic counter, which does not allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count();
        // SAFETY: the caller upholds `GlobalAlloc::alloc`'s contract.
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count();
        // SAFETY: the caller upholds `GlobalAlloc::alloc_zeroed`'s contract.
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        count();
        // SAFETY: the caller upholds `GlobalAlloc::realloc`'s contract.
        unsafe { System.realloc(ptr, layout, new_size) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: the caller upholds `GlobalAlloc::dealloc`'s contract.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

/// Iterates with allocation tracking until a `Finished` event (or `max`
/// iterations); events are drained without allocating.
fn run_tracked(r: &mut Rig, max: usize) -> Option<BendResult> {
    for _ in 0..max {
        TRACK.with(|t| t.set(true));
        let res = r.lp.iterate();
        TRACK.with(|t| t.set(false));
        res.expect("iterate");
        let mut finished = None;
        while let Some(e) = r.h.try_event() {
            if let CtlEvent::Finished(x) = e {
                finished = Some(x);
            }
        }
        if finished.is_some() {
            return finished;
        }
    }
    None
}

fn scenario(r: &mut Rig) {
    // Full cycle.
    r.h.send(Cmd::ZeroAngle).expect("send");
    r.h.send(Cmd::ZeroLength).expect("send");
    r.h.send(Cmd::SetTarget(30 * CPD)).expect("send");
    r.h.send(Cmd::Start).expect("send");
    assert_eq!(run_tracked(r, 1_000_000), Some(BendResult::Done));
    // Remote START (with re-check) and remote STOP.
    r.sim.press_remote_start(Some(1_000));
    r.sim.move_stop_to(r.sim.stop_position_mm() + 5.0);
    for _ in 0..200 {
        TRACK.with(|t| t.set(true));
        let res = r.lp.iterate();
        TRACK.with(|t| t.set(false));
        res.expect("iterate");
    }
    r.sim.press_remote_stop(Some(1_000));
    assert_eq!(run_tracked(r, 1_000_000), Some(BendResult::Stopped));
    // Lost edge while moving (a start is refused while STOP is held).
    r.sim.release_remote_stop();
    r.h.send(Cmd::Start).expect("send");
    for _ in 0..200 {
        TRACK.with(|t| t.set(true));
        let res = r.lp.iterate();
        TRACK.with(|t| t.set(false));
        res.expect("iterate");
    }
    r.sim.inject_lost_edges(Axis::Angle, 1, true);
    assert_eq!(run_tracked(r, 1_000_000), Some(BendResult::EncoderFault));
    // Rejected commands.
    r.h.send(Cmd::Start).expect("send");
    r.h.send(Cmd::Acknowledge).expect("send");
    for _ in 0..3 {
        TRACK.with(|t| t.set(true));
        let res = r.lp.iterate();
        TRACK.with(|t| t.set(false));
        res.expect("iterate");
    }
    while r.h.try_event().is_some() {}
}

#[test]
fn control_loop_does_not_allocate_after_warm_up() {
    let mut r = Rig::virt();
    // Warm-up: the same paths once, allocations allowed.
    scenario(&mut r);
    ALLOCATIONS.store(0, Ordering::SeqCst);
    // Measured run.
    scenario(&mut r);
    assert_eq!(ALLOCATIONS.load(Ordering::SeqCst), 0);
}
