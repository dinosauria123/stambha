//! An integrated GPU's share of RAM, as the device budgets it.
//!
//! The GPU's buffers are Linux's pages, and Linux may hold no more than the
//! share (the page catalog's limit). Neither the driver's heap sizes nor its
//! budget bound what it takes: RADV's budget is advisory and follows its own
//! use, and amdgpu only fails a submission (`Not enough memory for command
//! submission`) once a buffer it must place finds no page. So the device
//! refuses an allocation itself, at its out-of-memory answer, before the
//! share is gone, from what the platform says Linux holds of it now
//! ([`ShareState`]).
//!
//! The driver's heaps hold more than the guest's resources: its own
//! buffers (command streams, descriptor and shader arenas, queries), the
//! device's block slack and upload chunks, and the images' metadata. On
//! one 12 GB host with a 2 GiB share the heaps held 489M at the device's
//! first allocation and then grew 1.22 bytes for each byte the guest held
//! (1763M for 1045M held); on another session, 2058M for 1326M. So an
//! allocation is taken to cost [`GROWTH`] times its bytes in pages, and
//! what the guest held at the device's first allocation, with Linux's pages
//! then, is the base the growth starts from. The share's VRAM carve-out is
//! not counted in: it holds what the driver placed first.
//!
//! Guest RAM the device imports (IOSurfaces, no-copy buffers, heaps the CPU
//! reaches) is none of the share's: its pages are the guest's own, and Linux
//! keeps only their page tables and scatter lists. The device's callers leave
//! it out of every count here. Counted in, as it was until 0.6.5, it filled
//! the estimate with Linux far from the limit: a Raptor Lake laptop's desktop
//! on a 2880x1800 panel was refused an 18x14 texture with 2118 of 3524 MiB
//! held, and WindowServer died.
//!
//! An allocation is refused when either count would pass its line: the
//! estimate from the base, past the share less a margin ([`margin`]), or
//! what Linux really holds, past the share less a reserve ([`reserve`]).
//! i915 fills a buffer's pages at the next submission, which names every
//! buffer, so what Linux holds lags the device's allocations: to its count
//! go those made since a submission that completed ([`Settled`]).
use core::sync::atomic::{AtomicPtr, Ordering};

/// Bytes of driver memory each byte the guest holds costs, as a fraction:
/// 1.25, above the 1.07 to 1.22 measured.
pub const GROWTH: (u64, u64) = (5, 4);

/// What the platform says of an integrated GPU's share now.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ShareState {
    /// The bytes Linux holds of it: every page, the GPU's buffers' and its own.
    pub held: u64,
    /// The share's bytes.
    pub limit: u64,
}

/// What the device saw at its first allocation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Base {
    /// Linux's bytes then.
    pub held: u64,
    /// The bytes the device held then.
    pub guest: u64,
}

/// What the share held once a submission completed: Linux's bytes then, and
/// the device's own, all of whose pages that submission had Linux fill.
pub type Settled = Base;

/// A submission whose completion settles the share's count ([`Settled`]).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Mark {
    pub serial: u64,
    /// The least the device held of its own since the submission: what it
    /// allocated after a release may have no pages yet.
    pub guest: u64,
}

/// The platform's probe of a share: its state now, when there is one.
pub type Probe = fn() -> Option<ShareState>;

/// A device's share: the probe, and what the device saw at its first
/// allocation, once it made one.
#[derive(Clone, Copy, Debug)]
pub struct Budget {
    pub probe: Probe,
    pub base: Option<Base>,
    pub settled: Option<Settled>,
    pub mark: Option<Mark>,
}

impl Budget {
    /// The budget under `probe` of a device that allocated nothing yet.
    pub fn new(probe: Probe) -> Self {
        Self {
            probe,
            base: None,
            settled: None,
            mark: None,
        }
    }

    /// Notes that submission `serial` went to the GPU with the device
    /// holding `guest` bytes of its own, unless an earlier one still runs.
    pub fn submitted(&mut self, serial: u64, guest: u64) {
        self.mark.get_or_insert(Mark { serial, guest });
    }

    /// Settles the share's count once the marked submission completed, the
    /// device holding `guest` bytes of its own now.
    pub fn completed(&mut self, serial: u64, guest: u64) {
        let Some(mark) = self.mark.filter(|mark| mark.serial <= serial) else {
            return;
        };
        self.mark = None;
        if let Some(state) = (self.probe)() {
            self.settled = Some(Settled {
                held: state.held,
                guest: mark.guest.min(guest),
            });
        }
    }

    /// Whether the share would not hold an allocation of `request` bytes,
    /// the device holding `guest` bytes of its own ([`refuses`]). The first
    /// asks the share's state is the base the growth starts from.
    pub fn refuses(&mut self, guest: u64, request: u64) -> bool {
        let Some(state) = (self.probe)() else {
            return false;
        };
        if let Some(mark) = &mut self.mark {
            mark.guest = mark.guest.min(guest);
        }
        let base = *self.base.get_or_insert(Base {
            held: state.held,
            guest,
        });
        refuses(state, base, self.settled, guest, request)
    }
}

static PROBE: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// Sets what the device asks for the share's state: the platform's count
/// of Linux's pages, which it sets before the device opens when an
/// integrated GPU has a share.
pub fn set_probe(probe: Probe) {
    PROBE.store(probe as *mut (), Ordering::Release);
}

/// The platform's probe of the share, when one was set.
pub fn probe() -> Option<Probe> {
    let probe = PROBE.load(Ordering::Acquire);
    // SAFETY: only `set_probe` stores here, a function of this type.
    (!probe.is_null()).then(|| unsafe { core::mem::transmute::<*mut (), Probe>(probe) })
}

/// The budget of a device whose GPU is `unified` (shares the processor's
/// memory, as Vulkan's device type says of it), under `probe`: only such a
/// GPU takes its memory from the share. A discrete GPU beside an integrated
/// one (a laptop's NVIDIA or AMD GPU beside its AMD or Intel graphics) works
/// in its VRAM and is never budgeted by the share, nor told it.
pub fn budget(probe: Option<Probe>, unified: bool) -> Option<Budget> {
    probe.filter(|_| unified).map(Budget::new)
}

/// The share kept free of allocations: a sixteenth, at least 64 MiB, for
/// Linux's own pages and the work a refused allocation leaves in flight.
pub fn margin(limit: u64) -> u64 {
    (limit / 16).max(64 << 20)
}

/// The share kept free of what Linux really holds: an eighth, at most 448
/// MiB, and never less than the [`margin`]. The estimate kept Linux well
/// short of its limit while it counted the guest's own RAM; the pages the
/// driver and Linux take for themselves between two allocations of the
/// device's now come out of this.
pub fn reserve(limit: u64) -> u64 {
    (limit / 8).min(448 << 20).max(margin(limit))
}

fn growth(bytes: u64) -> u64 {
    bytes.saturating_mul(GROWTH.0) / GROWTH.1
}

/// The memory the guest is told it works in: what the share has left past
/// the margin, at [`GROWTH`] driver bytes for each of the guest's.
pub fn working_set(state: ShareState) -> u64 {
    let left = state
        .limit
        .saturating_sub(state.held)
        .saturating_sub(margin(state.limit));
    left.saturating_mul(GROWTH.1) / GROWTH.0
}

/// The pages Linux holds, or will once the device's next submission fills
/// what it allocated since `settled`, the device holding `guest` bytes of
/// its own now.
fn taken(state: ShareState, settled: Option<Settled>, guest: u64) -> u64 {
    let since = settled.map_or(0, |settled| match guest.checked_sub(settled.guest) {
        Some(more) => settled.held.saturating_add(growth(more)),
        None => settled.held.saturating_sub(settled.guest - guest),
    });
    state.held.max(since)
}

/// Whether an allocation of `request` bytes must be refused, the device
/// holding `guest` bytes now, imported guest RAM aside, and the share being
/// in `state`.
pub fn refuses(
    state: ShareState,
    base: Base,
    settled: Option<Settled>,
    guest: u64,
    request: u64,
) -> bool {
    let estimate = base
        .held
        .saturating_add(growth(guest.saturating_sub(base.guest)));
    let past = |pages: u64, kept: u64| {
        pages.saturating_add(growth(request)).saturating_add(kept) > state.limit
    };
    past(estimate, margin(state.limit)) || past(taken(state, settled, guest), reserve(state.limit))
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIB: u64 = 1 << 20;

    /// On a laptop with an integrated GPU and a discrete one, the share's
    /// probe is set, but only the integrated GPU's device is budgeted by it.
    #[test]
    fn only_a_unified_gpus_device_is_budgeted_by_the_share() {
        fn state() -> Option<ShareState> {
            Some(ShareState {
                held: 0,
                limit: 2560 * MIB,
            })
        }
        assert!(budget(Some(state), false).is_none());
        let unified = budget(Some(state), true).unwrap();
        assert_eq!((unified.probe)(), state());
        assert!(unified.base.is_none());
        assert!(budget(None, true).is_none());
    }

    #[test]
    fn the_guest_is_told_what_the_share_backs() {
        // A 2.5 GiB share with 480M of Linux's pages at the device's open.
        let state = ShareState {
            held: 480 * MIB,
            limit: 2560 * MIB,
        };
        assert_eq!(margin(state.limit), 160 * MIB);
        assert_eq!(working_set(state), 1536 * MIB);
        // A small share keeps its 64 MiB margin; a full one tells nothing.
        let small = ShareState {
            held: 200 * MIB,
            limit: 512 * MIB,
        };
        assert_eq!(working_set(small), 198 * MIB + MIB * 2 / 5);
        let full = ShareState {
            held: 2560 * MIB,
            limit: 2560 * MIB,
        };
        assert_eq!(working_set(full), 0);
    }

    #[test]
    fn allocations_stop_before_the_share_is_gone() {
        let limit = 2048 * MIB;
        let base = Base {
            held: 489 * MIB,
            guest: 0,
        };
        let now = |held| ShareState { held, limit };
        // The run that filled its GTT held 1045M, which a whole share
        // backs; at 1300M the growth passes it, with Linux's pages not yet
        // all taken.
        assert!(!refuses(now(1400 * MIB), base, None, 1045 * MIB, 4 * MIB));
        assert!(refuses(now(1400 * MIB), base, None, 1300 * MIB, 4 * MIB));
        // Early, with room, an allocation is made.
        assert!(!refuses(now(600 * MIB), base, None, 300 * MIB, 64 * MIB));
        // Linux's own count decides when it is past the growth: pages the
        // guest freed but the driver kept, or Linux's own.
        assert!(refuses(now(1950 * MIB), base, None, 100 * MIB, MIB));
        // A request too large for what is left is refused at once.
        assert!(refuses(now(600 * MIB), base, None, 300 * MIB, 1024 * MIB));
        // The device holding less than at its base takes the base's pages.
        assert!(!refuses(now(0), base, None, 0, MIB));
    }

    /// Refusals in testers' logs, WindowServer dying within seconds of most:
    /// MiB of the share, of Linux's pages as the device opened and at the
    /// refusal, what the device held with the guest RAM it imported, the
    /// request, and the GPU's VRAM carve-out. Those logs do not say what was
    /// imported, so the device's own memory is taken as the most it can have
    /// been: every page Linux took since the device opened, and the whole
    /// carve-out. Counting the imports refuses each; leaving them out allows
    /// each.
    #[test]
    fn refusals_that_ended_windowserver_are_allowed_without_the_imports() {
        let logged = [
            // Raptor Lake, 2880x1800 (ashu): an RGBA16F texture at 1083
            // s with nothing in flight, of 16M or more as the old rule
            // refused it, and a 2880x2880 image of 12 levels at 2034 s.
            [3524, 203, 2118, 2465, 20, 0],
            [3524, 203, 1967, 2503, 44, 0],
            // Ice Lake UHD (android_artisan): a 1920x1080 RGBA16F.
            [3568, 156, 2648, 2549, 8, 0],
            // UHD 630 (aeosxii).
            [3574, 210, 2356, 2515, 1, 0],
            // Vega 7 (ShadowStrike), amdgpu: 1400M held of 2560M.
            [2560, 498, 1400, 1527, 8, 512],
        ];
        for [limit, opened, held, device, request, carve_out] in
            logged.map(|row| row.map(|m| m * MIB))
        {
            let base = Base {
                held: opened,
                guest: 0,
            };
            let state = ShareState { held, limit };
            assert!(refuses(state, base, None, device, request));
            let own = device.min(held - opened + carve_out);
            let settled = Some(Settled { held, guest: own });
            assert!(!refuses(state, base, settled, own, request));
        }
    }

    /// i915 fills a buffer's pages at the next submission: until one has
    /// completed since, Linux's count does not show what the device
    /// allocated, and the share still stops it before the limit.
    #[test]
    fn allocations_with_no_pages_yet_stop_before_the_share_is_gone() {
        use core::sync::atomic::{AtomicU64, Ordering};
        static HELD: AtomicU64 = AtomicU64::new(203 << 20);
        const LIMIT: u64 = 3524 << 20;
        fn state() -> Option<ShareState> {
            Some(ShareState {
                held: HELD.load(Ordering::Relaxed),
                limit: LIMIT,
            })
        }
        let mut budget = Budget::new(state);
        assert!(!budget.refuses(0, MIB));
        // The driver's own memory made Linux hold 2400M for 1200M of the
        // device's, more than the estimate from the base.
        budget.submitted(1, 1200 * MIB);
        HELD.store(2400 * MIB, Ordering::Relaxed);
        budget.completed(1, 1200 * MIB);
        // 16M at a time with no submission: Linux's count stands still.
        let mut own = 1200 * MIB;
        while !budget.refuses(own, 16 * MIB) {
            own += 16 * MIB;
        }
        let pages = 2400 * MIB + (own - 1200 * MIB);
        assert!(pages > 2800 * MIB, "{}M", pages / MIB);
        assert!(pages <= LIMIT - reserve(LIMIT), "{}M", pages / MIB);
        // What the device frees makes room before Linux's count settles,
        // and what it then allocates takes it again.
        own -= 400 * MIB;
        assert!(!budget.refuses(own, 16 * MIB));
        own += 400 * MIB;
        assert!(budget.refuses(own, 16 * MIB));
    }

    /// A release between a submission and its completion leaves what the
    /// device allocated after it without pages, which the settled count
    /// then does not take for filled.
    #[test]
    fn memory_allocated_after_the_submission_is_not_taken_for_filled() {
        fn state() -> Option<ShareState> {
            Some(ShareState {
                held: 900 * MIB,
                limit: 2560 * MIB,
            })
        }
        let mut budget = Budget::new(state);
        assert!(!budget.refuses(1000 * MIB, MIB));
        budget.submitted(7, 1000 * MIB);
        // 300M released, then allocated again.
        assert!(!budget.refuses(700 * MIB, 300 * MIB));
        budget.completed(6, 1000 * MIB);
        assert_eq!(budget.settled, None, "the marked submission still runs");
        budget.completed(7, 1000 * MIB);
        let settled = Settled {
            held: 900 * MIB,
            guest: 700 * MIB,
        };
        assert_eq!(budget.settled, Some(settled));
        assert_eq!(budget.mark, None);
        assert_eq!(
            taken(state().unwrap(), budget.settled, 1000 * MIB),
            1275 * MIB
        );
    }

    #[test]
    fn the_reserve_is_never_under_the_margin() {
        for (limit, kept) in [(522, 65), (3524, 440), (6144, 448), (7594, 474)] {
            let limit = limit * MIB;
            assert_eq!(reserve(limit) / MIB, kept);
            assert!(reserve(limit) >= margin(limit));
        }
    }
}
