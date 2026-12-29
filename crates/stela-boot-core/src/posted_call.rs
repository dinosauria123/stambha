//! A call a guest processor posts for the boot processor's Linux tasks to
//! perform, and the bounds of the poster's wait.
//!
//! A guest processor spinning in one exit for longer than about half a
//! second makes XNU panic. A posted call no task has taken by
//! [`WITHDRAW_MS`] is withdrawn: its poster answers the caller
//! `ETIMEDOUT` and reports it, and the task that meets the call later frees
//! it unperformed. A call a task already performs cannot be withdrawn, as
//! the ioctl writes the caller's memory: its poster reports it and waits on,
//! and a call still running at [`STOP_MS`] ends in a named stop rather than
//! a processor spinning forever ([`crate::bounded_spin`]).
use core::sync::atomic::{AtomicU32, Ordering};

/// How long a posted call may wait for a task to take it: 400 ms, still
/// under XNU's half second. At 300 ms, the boot processor's GPU pump held
/// for 350 to 364 ms on a UHD 630 and an Iris Xe withdrew a GPU call that
/// was about to be taken, and WindowServer crashed (stambha issue #52).
pub const WITHDRAW_MS: u64 = 400;
/// How long a posted call a task performs may run before the boot stops:
/// past the slowest reset a kernel driver gives a hung GPU, so that the
/// driver's reset ends the call, which fails, the device is lost and
/// WindowServer restarts on a reopened one. i915 with GuC submission on a
/// Gen12 render engine takes up to [`I915_GUC_RESET_MS`]: its heartbeat
/// raises a stuck engine's priority a beat after it found it stuck, and
/// GuC then waits the render engine's 7.5 s preemption timeout before it
/// resets the context. dev64's Iris Xe recovered from a hung execbuffer
/// 5.6 s after it was first reported in test 4, and test 5's 10 s stop
/// came first in both of its boots, before i915 reset anything.
pub const STOP_MS: u64 = 30_000;
/// How long a posted call that no task took waits on before it is withdrawn,
/// where its PE stays reachable meanwhile (a guest's GPU call, or host work
/// the PE serves) and the guest call cannot be made again: past the boot
/// processor's longest observed holds by one firmware method (EC queries
/// that run AML's Sleep(1000), 1.0 to 2.0 s on a TECNO K15S, stambha issue
/// #147, and an i7-9700's UHD 630). A shorter wait answered `ETIMEDOUT`,
/// which Mesa took for a lost device (`DRM_IOCTL_SYNCOBJ_QUERY`, a
/// `TIMESTAMP` read), and a buffer's close refused stopped the boot. The
/// reachable PE holds macOS's clock past the stall limit for an interrupt
/// or IPI that waits for it, so macOS waits instead of panicking.
pub const HELD_CALL_MS: u64 = 2_500;
/// The longest i915 with GuC submission takes to reset a hung Gen12 render
/// context: two of its heartbeats (`DRM_I915_HEARTBEAT_INTERVAL`, 2.5 s),
/// one that finds the engine stuck and one that raises its priority, then
/// the render engine's preemption timeout
/// (`DRM_I915_PREEMPT_TIMEOUT_COMPUTE`, 7.5 s on Gen12).
pub const I915_GUC_RESET_MS: u64 = 2 * 2_500 + 7_500;
/// The longest a posted DRM fence wait may wait in a deferred job's slice,
/// which gives its processor back while it waits: the bound of the GPU
/// backend's own idle waits. A wait asking for longer, as Mesa's
/// `vkQueueWaitIdle` does with no timeout, ends at its bound with `ETIME`,
/// its caller's answer for a wait that timed out. Linux sleeps in such a
/// wait until the fence signals, which on a channel that hangs without a
/// channel error is when the scheduler's 10 s job timeout kills the
/// channel; that is [`STOP_MS`] after the post at the earliest, so a guest
/// processor spinning on it would always reach the stop first.
pub const WAIT_MS: u64 = 1_000;
/// The longest a posted DRM fence wait may hold its processor anywhere
/// else, in one exit: under half of XNU's half second. A fence wait no
/// task took by then is withdrawn and answered `ETIME` too. A caller that
/// needs longer waits again from a later exit, as the GPU backend's idle
/// steps do.
pub const HELD_WAIT_MS: u64 = 200;

/// When a posted call `request` no task took is withdrawn: a fence wait at
/// [`HELD_WAIT_MS`], as it never holds its processor longer, any other at
/// [`WITHDRAW_MS`].
pub const fn withdraw_ms(request: u32) -> u64 {
    if wait_timeout_offset(request).is_some() {
        HELD_WAIT_MS
    } else {
        WITHDRAW_MS
    }
}

/// `DRM_IOCTL_SYNCOBJ_WAIT`: `struct drm_syncobj_wait`, 40 bytes.
pub const SYNCOBJ_WAIT: u32 = 0xc028_64c3;
/// `DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT`: `struct drm_syncobj_timeline_wait`,
/// 48 bytes.
pub const SYNCOBJ_TIMELINE_WAIT: u32 = 0xc030_64ca;

/// The byte offset of the absolute `timeout_nsec` (CLOCK_MONOTONIC, signed)
/// in the argument of the fence wait `request`, None for other requests.
pub const fn wait_timeout_offset(request: u32) -> Option<usize> {
    match request {
        // handles, then timeout_nsec.
        SYNCOBJ_WAIT => Some(8),
        // handles, points, then timeout_nsec.
        SYNCOBJ_TIMELINE_WAIT => Some(16),
        _ => None,
    }
}

/// The deadline a posted fence wait asking for `timeout` (absolute, in the
/// monotonic clock that reads `now` nanoseconds) runs to instead, `bound_ms`
/// ([`WAIT_MS`] or [`HELD_WAIT_MS`]) from `now`: None when it ends within
/// that already, polls, or has passed.
pub const fn bounded_wait_deadline(timeout: i64, now: u64, bound_ms: u64) -> Option<i64> {
    let bound = now.saturating_add(bound_ms * 1_000_000);
    let bound = if bound > i64::MAX as u64 {
        i64::MAX
    } else {
        bound as i64
    };
    if timeout > bound { Some(bound) } else { None }
}

const POSTED: u32 = 0;
const TAKEN: u32 = 1;
const WITHDRAWN: u32 = 2;

/// Who has a posted call: its poster, a task that performs it, or nobody
/// once the poster withdrew it. Exactly one of [`Self::take`] and
/// [`Self::withdraw`] succeeds.
#[derive(Debug, Default)]
pub struct Claim(AtomicU32);

impl Claim {
    pub const fn new() -> Self {
        Self(AtomicU32::new(POSTED))
    }

    /// A task takes the call to perform it. False when its poster withdrew
    /// it: the poster no longer waits, and the task frees the call's storage
    /// without performing it.
    pub fn take(&self) -> bool {
        match self
            .0
            .compare_exchange(POSTED, TAKEN, Ordering::AcqRel, Ordering::Acquire)
        {
            Ok(_) => true,
            Err(state) => state == TAKEN,
        }
    }

    /// The poster withdraws the call, its wait at [`WITHDRAW_MS`]. True when
    /// no task took it: the poster answers its caller without it and leaves
    /// the call's storage to the task that meets it. False when a task
    /// performs it: the poster waits for its result.
    pub fn withdraw(&self) -> bool {
        match self
            .0
            .compare_exchange(POSTED, WITHDRAWN, Ordering::AcqRel, Ordering::Acquire)
        {
            Ok(_) => true,
            Err(state) => state == WITHDRAWN,
        }
    }

    /// Whether the poster withdrew the call.
    pub fn withdrawn(&self) -> bool {
        self.0.load(Ordering::Acquire) == WITHDRAWN
    }

    /// Whether a task took the call to perform it.
    pub fn taken(&self) -> bool {
        self.0.load(Ordering::Acquire) == TAKEN
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_call_taken_first_cannot_be_withdrawn() {
        let claim = Claim::new();
        assert!(!claim.taken());
        assert!(claim.take());
        assert!(claim.taken());
        assert!(!claim.withdraw());
        assert!(!claim.withdrawn());
        assert!(claim.take(), "taking again changes nothing");
    }

    #[test]
    fn a_call_withdrawn_first_is_never_performed() {
        let claim = Claim::new();
        assert!(claim.withdraw());
        assert!(claim.withdrawn());
        assert!(!claim.take());
        assert!(!claim.taken());
        assert!(claim.withdraw(), "withdrawing again changes nothing");
    }

    #[test]
    fn the_bounds_stay_inside_xnus_half_second_and_stop_after_it() {
        const _: () = assert!(WITHDRAW_MS < 500 && STOP_MS > 500);
    }

    #[test]
    fn a_reachable_call_outwaits_a_second_held_by_firmware_and_ends_before_the_stop() {
        const _: () = assert!(HELD_CALL_MS > 2 * WITHDRAW_MS && HELD_CALL_MS >= 2_000);
        const _: () = assert!(HELD_CALL_MS + WAIT_MS < STOP_MS);
    }

    #[test]
    fn a_hung_gpu_is_reset_by_its_driver_before_the_stop() {
        // i915's slowest GuC reset of a Gen12 render context, with room for
        // the reset itself and the call's failing after it.
        const _: () = assert!(I915_GUC_RESET_MS == 12_500);
        const _: () = assert!(STOP_MS >= 2 * I915_GUC_RESET_MS);
    }

    #[test]
    fn a_fence_wait_ends_before_the_stop_and_a_held_one_within_xnus_bound() {
        const _: () = assert!(WITHDRAW_MS + WAIT_MS < STOP_MS);
        // Withdrawn or ended at the same bound: a held processor spends
        // at most this in one fence wait, half of XNU's half second.
        const _: () = assert!(HELD_WAIT_MS <= 250 && HELD_WAIT_MS < WITHDRAW_MS);
    }

    #[test]
    fn a_fence_wait_without_a_timeout_ends_at_the_bound() {
        let now = 5_000_000_000;
        for bound_ms in [WAIT_MS, HELD_WAIT_MS] {
            let bound = (now + bound_ms * 1_000_000) as i64;
            // Mesa's vkQueueWaitIdle: UINT64_MAX, i64::MAX once converted.
            assert_eq!(bounded_wait_deadline(i64::MAX, now, bound_ms), Some(bound));
            assert_eq!(bounded_wait_deadline(bound + 1, now, bound_ms), Some(bound));
            assert_eq!(bounded_wait_deadline(bound, now, bound_ms), None);
            assert_eq!(bounded_wait_deadline(now as i64 + 1, now, bound_ms), None);
            // A poll or a passed deadline stays as it is.
            assert_eq!(bounded_wait_deadline(0, now, bound_ms), None);
            assert_eq!(bounded_wait_deadline(-1, now, bound_ms), None);
            assert_eq!(bounded_wait_deadline(i64::MAX, u64::MAX, bound_ms), None);
        }
    }

    #[test]
    fn a_fence_wait_no_task_took_is_withdrawn_at_the_held_bound() {
        assert_eq!(withdraw_ms(SYNCOBJ_WAIT), HELD_WAIT_MS);
        assert_eq!(withdraw_ms(SYNCOBJ_TIMELINE_WAIT), HELD_WAIT_MS);
        assert_eq!(withdraw_ms(0xc030_6480), WITHDRAW_MS);
    }

    #[test]
    fn only_fence_waits_have_a_timeout() {
        assert_eq!(wait_timeout_offset(SYNCOBJ_WAIT), Some(8));
        assert_eq!(wait_timeout_offset(SYNCOBJ_TIMELINE_WAIT), Some(16));
        // DRM_IOCTL_SYNCOBJ_DESTROY and NOUVEAU_GEM_NEW.
        assert_eq!(wait_timeout_offset(0xc008_64c0), None);
        assert_eq!(wait_timeout_offset(0xc030_6480), None);
    }
}
