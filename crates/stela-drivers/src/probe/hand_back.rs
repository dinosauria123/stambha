//! The Wi-Fi functions to hand back before the PC restarts or powers off,
//! as Linux runs each driver's `shutdown` then: kept here as the probe
//! attaches them or fails to start them, taken once by the stop.
use crate::net::wifi::mediatek::attach::HandBack;
use alloc::{string::String, vec::Vec};
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, Ordering},
};

struct Kept {
    busy: AtomicBool,
    functions: UnsafeCell<Vec<(String, HandBack)>>,
}

// SAFETY: `functions` is reached only between a successful swap of `busy`
// to true and its release ([`with`]), so one processor at a time.
unsafe impl Sync for Kept {}

static KEPT: Kept = Kept {
    busy: AtomicBool::new(false),
    functions: UnsafeCell::new(Vec::new()),
};

fn with<R>(f: impl FnOnce(&mut Vec<(String, HandBack)>) -> R) -> R {
    while KEPT
        .busy
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        stela_driver_base::spinning();
    }
    // SAFETY: `busy` is held, so this is the only reference.
    let result = f(unsafe { &mut *KEPT.functions.get() });
    KEPT.busy.store(false, Ordering::Release);
    result
}

/// Keep the hand-back of the function at `location`.
pub fn keep(location: String, hand_back: HandBack) {
    with(|functions| functions.push((location, hand_back)));
}

/// Every hand-back kept, in attach order, for the stop to run.
pub fn take() -> Vec<(String, HandBack)> {
    with(core::mem::take)
}
