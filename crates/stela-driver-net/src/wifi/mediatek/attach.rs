// SPDX-License-Identifier: BSD-3-Clause-Clear
// Copyright (C) 2020-2023 MediaTek Inc.
//! One claimed MT7925 function taken from its registers to a managed station
//! link: `mt7925_pci_probe` identifies and boots it, `mt7925_regd_update`
//! programs its country, `mt7925_mac_init` and `mt7925_start` bring up its
//! MAC on mac80211's default channel, and `mt7925_add_interface` registers
//! its station interface, which a [`Station`] then keeps connected.
use super::{
    acpi::Sar,
    bootstrap::{
        self, Controller,
        client::{
            self, Client, Environment, LinkControlError, ManagedClient, ManagedLink, PolicyError,
        },
    },
    control,
    firmware::{
        self, LoadError, Requests,
        clc::{Environment as ClcEnvironment, Inputs as ClcInputs},
    },
    identity::{Chip, PciIdentity},
    mcu::device::Context,
    registers::MmioBar,
    ring::MmioQueue,
    station::{Recover, Station, Wifi},
};
use crate::{
    Clock, Mac,
    bus::dma::{mapping::DmaDomain, memory::PageSource},
    firmware::Provider,
    wifi::{
        network::Network,
        regulatory::database::{self, Country, Database},
    },
};
use alloc::{boxed::Box, format, string::String, sync::Arc, vec::Vec};
use core::{any::Any, fmt, ptr::NonNull, task::Poll};
use stela_driver_base::{
    entropy::Entropy,
    stepped::{Stepped, block_on},
};

/// The services and platform facts the attach borrows.
pub struct Inputs {
    pub firmware: &'static dyn Provider,
    pub pages: &'static dyn PageSource,
    pub clock: Clock,
    /// Whether `owner`'s function raises an MSI the caller has routed.
    pub vector: bool,
    /// `mt76_pci_aspm_supported`: whether the function's link enables ASPM.
    pub aspm: bool,
    /// regulatory.db, whose country the network names, or the world domain
    /// `00` cfg80211 starts from when it names none.
    pub database: Database,
    pub network: Network,
    pub sar: Sar,
    /// The source of the station's handshake nonces.
    pub entropy: Arc<dyn Entropy>,
}

/// Why the function did not reach a managed link. Every owner the device may
/// still reach stays held.
#[derive(Debug)]
pub enum AttachError {
    /// No MT7921, MT7922 or MT7925: an MT7920 or another MediaTek ID.
    UnsupportedChip(PciIdentity),
    /// No regulatory database loaded, so the radio may not transmit.
    NoRegulatoryDatabase,
    /// regulatory.db holds no usable rules for the network's country.
    Country([u8; 2], database::Error),
    Firmware(LoadError),
    Bootstrap(bootstrap::Error),
    /// The firmware reports no valid station address and no entropy gives a
    /// random one.
    NoAddress,
    /// The country enables no channel the radio may start on.
    NoChannel,
    Client(client::Error),
    Policy(PolicyError),
    Link(LinkControlError),
}

impl From<bootstrap::Error> for AttachError {
    fn from(error: bootstrap::Error) -> Self {
        Self::Bootstrap(error)
    }
}

/// What is known of a refused ownership. The refusals read so far, on RZ616
/// (MT7922) cards, followed restarts that kept the PC powered, a first start
/// of Stambha among them, and klangfan's (2026-12-06) and coolrangel's
/// (2026-12-17) Wi-Fi started after a power-off. MiniSkoot32's did not: it
/// failed after a power-off too (2026-12-17), and he reports the same after
/// several. So a power-off is no cure to promise, and the cause is unknown.
pub const OWNERSHIP_REFUSAL: &str = "The chip did not let the driver take it over, before or \
     after resets of its Wi-Fi part. The cause is not known; turning the PC fully off and on \
     helped on some PCs and not on others";

impl fmt::Display for AttachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Firmware(error) => write!(f, "{error}"),
            Self::Bootstrap(
                error @ bootstrap::Error::Control(control::Error::DriverOwnRefused { .. }),
            ) => write!(f, "{error}. {OWNERSHIP_REFUSAL}"),
            Self::Bootstrap(error) => write!(f, "{error}"),
            Self::Link(error) => write!(f, "{error}"),
            Self::NoRegulatoryDatabase => f.write_str("MediaTek Wi-Fi: no regulatory database"),
            Self::Country(alpha2, error) => write!(
                f,
                "MediaTek Wi-Fi: regulatory.db country {}: {error:?}",
                alpha2.escape_ascii()
            ),
            error => write!(f, "MediaTek Wi-Fi attach: {error:?}"),
        }
    }
}

/// A kept station connection and what limits it without stopping it.
pub struct Attached<C: 'static> {
    pub station: Wifi<C>,
    /// The firmware offers its own regulatory domain
    /// (`MT7925_REGD_SUPPORTED`). The link programs and verifies
    /// regulatory.db's country instead, so the firmware's stays unused.
    pub firmware_domain_unused: bool,
    /// The firmware reported no valid station address, so the station took
    /// a random locally administered one, as `mt76_eeprom_override` does.
    pub random_address: bool,
    /// What the chip read when it refused the driver's first ownership
    /// requests and gave way to a later one.
    pub own_refusal: Option<control::OwnRefusal>,
    /// The function's hand-back before a restart or power-off.
    pub hand_back: HandBack,
}

/// What hands a started function back, or one whose start failed, before
/// the PC restarts or powers off, as Linux's `mt7921_pci_shutdown` and `mt7925_pci_shutdown` do
/// ([`control::Control::hand_back`]): the function's BAR0 window and the
/// owner that keeps it mapped.
pub struct HandBack {
    chip: Chip,
    base: NonNull<u8>,
    bytes: usize,
    owner: Arc<dyn Any>,
    clock: Clock,
    aspm: bool,
}

impl HandBack {
    /// The chip the function is.
    pub fn chip(&self) -> Chip {
        self.chip
    }

    /// Hand the function back.
    ///
    /// # Safety
    /// The PC restarts or powers off next: nothing uses the function's
    /// station, rings, engine or firmware again, and no other path drives
    /// its registers meanwhile.
    pub unsafe fn run(&self) -> Result<control::HandedBack, String> {
        // SAFETY: `attach`'s contract: the window is this function's
        // exclusively claimed, uncached BAR0, kept by `owner`.
        let io = unsafe { MmioBar::from_owned_window(self.base, self.bytes, self.owner.clone()) }
            .map_err(|error| format!("{error:?}"))?;
        // SAFETY: the chip comes from the function's own PCI IDs; `run`'s
        // contract leaves no other user of its registers.
        let registers = unsafe { super::registers::Registers::new(self.chip, io) };
        // SAFETY: the clock was calibrated for the attach on this machine;
        // `run`'s contract makes these registers this control's alone.
        let mut control = unsafe { control::Control::new(registers, self.clock) }
            .map_err(|error| format!("{error:?}"))?;
        // SAFETY: `run`'s contract: nothing uses the controller again.
        Ok(block_on(unsafe { control.hand_back(self.aspm) }))
    }
}

/// `mt76_eeprom_override`: the firmware's station address when it is a
/// valid unicast address, else `eth_random_addr`'s random locally
/// administered unicast address; `None` only when no entropy is available.
fn station_address(reported: Option<Mac>, entropy: &dyn Entropy) -> Option<(Mac, bool)> {
    if let Some(mac) = reported.filter(|mac| !mac.is_multicast() && mac.0 != [0; 6]) {
        return Some((mac, false));
    }
    let mut bytes = [0; 6];
    entropy.fill(&mut bytes).ok()?;
    bytes[0] = (bytes[0] & 0xfe) | 0x02;
    Some((Mac(bytes), true))
}

/// The band the first interface is created on. The MT7925 firmware takes
/// `0xff`, no band yet. The MT7921/22 firmware has no such value: an
/// interface left on `0xff` keeps its OMAC address unbound, so unicast
/// frames to the station never arrive. Its interface sits on band 0, as in
/// `mt76_connac_mcu_uni_add_dev`.
fn first_interface_band(chip: Chip) -> u8 {
    if chip == Chip::Mt7925 { 0xff } else { 0 }
}

/// `MT792x_MCU_INIT_RETRY_COUNT`: how many times a bring-up is tried, each
/// after a WLAN subsystem reset, before the function is given up.
pub const BRING_UP_ATTEMPTS: u32 = 10;

/// Whether the function stopped answering its registers (`bus_hung`), so
/// nothing more is asked of it.
fn gone(error: &AttachError) -> bool {
    matches!(
        error,
        AttachError::Bootstrap(bootstrap::Error::Control(
            control::Error::Unavailable { .. } | control::Error::Register(_)
        ))
    )
}

/// Whether a failed bring-up may succeed after a WLAN subsystem reset, as
/// `mt7925_init_hardware` retries `__mt7925_init_hardware`. A function that
/// stopped answering (`bus_hung`), one that refused ownership through every
/// round of its own requests and resets, missing firmware or regulatory input, or
/// a refused chip never will.
fn retryable(error: &AttachError) -> bool {
    match error {
        _ if gone(error) => false,
        AttachError::Bootstrap(bootstrap::Error::Control(control::Error::DriverOwnRefused {
            ..
        })) => false,
        AttachError::Bootstrap(_) => true,
        _ => false,
    }
}

/// Run `attempt` until it succeeds, at most [`BRING_UP_ATTEMPTS`] times,
/// while its failure is [`retryable`] and the device's start budget has not
/// expired.
async fn with_retries<T>(
    mut attempt: impl AsyncFnMut() -> Result<T, AttachError>,
) -> Result<T, AttachError> {
    let mut tries = 0;
    loop {
        tries += 1;
        match attempt().await {
            Err(error)
                if tries < BRING_UP_ATTEMPTS
                    && retryable(&error)
                    && !stela_driver_base::budget::is_expired() => {}
            outcome => return outcome,
        }
    }
}

/// An attached function's managed link.
pub type Link<C> = ManagedLink<MmioBar, MmioQueue, C, &'static dyn PageSource>;
/// A function's controller.
type Native<C> = Controller<MmioBar, MmioQueue, C>;
/// A failed bring-up, with the controller to release after the next reset.
type Failed<C> = (AttachError, Option<Native<C>>);

/// A function brought up to a managed link.
pub struct BroughtUp<C: 'static> {
    pub link: Link<C>,
    pub interface: Context,
    pub firmware_domain_unused: bool,
    pub random_address: bool,
}

/// Everything a bring-up of one claimed MT7925 needs, kept so that the
/// function can be brought up again after a failed attempt or a chip reset.
pub struct Hardware<C: 'static> {
    pci: PciIdentity,
    base: NonNull<u8>,
    bytes: usize,
    resource: Arc<C>,
    domain: Arc<dyn DmaDomain>,
    firmware: &'static dyn Provider,
    pages: &'static dyn PageSource,
    clock: Clock,
    vector: bool,
    aspm: bool,
    alpha2: [u8; 2],
    country: Country,
    sar: Sar,
    entropy: Arc<dyn Entropy>,
    /// Controllers of failed attempts, released once a later attempt's WLAN
    /// subsystem reset has stopped their DMA.
    failed: Vec<Native<C>>,
    /// The bring-up runs from station polls: every command waits at most the
    /// runtime bound.
    polled: bool,
    /// The last ownership refusal a later request ended.
    own_refusal: Option<control::OwnRefusal>,
}

impl<C: 'static> Hardware<C> {
    /// Bring the function up, retried after a WLAN subsystem reset as
    /// `mt7925_init_hardware` does. `address` keeps a station address over
    /// a chip reset; `None` takes the firmware's.
    pub async fn bring_up(&mut self, address: Option<Mac>) -> Result<BroughtUp<C>, AttachError> {
        with_retries(async || self.attempt(address).await).await
    }

    /// Release the controllers of failed attempts after a WLAN subsystem
    /// reset under a newer controller; one that does not release stays held.
    fn release_failed(&mut self) {
        for mut controller in self.failed.drain(..) {
            // SAFETY: the newer controller's install reset the WLAN subsystem
            // (WFSYS) with WFDMA stopped and every ring base reprogrammed, so
            // the failed controller's firmware and DMA no longer reach its
            // memory, and nothing else uses it.
            if unsafe { controller.retire_after_quiesce() }.is_err() {
                core::mem::forget(controller);
            }
        }
    }

    async fn attempt(&mut self, address: Option<Mac>) -> Result<BroughtUp<C>, AttachError> {
        let owner: Arc<dyn Any> = self.resource.clone();
        // SAFETY: `attach`'s contract holds for the kept window and owner.
        let (identity, refusal) = unsafe {
            bootstrap::identify(
                self.pci,
                self.base,
                self.bytes,
                owner.clone(),
                self.clock,
                self.aspm,
            )
        }
        .await?;
        self.own_refusal = refusal.or(self.own_refusal);
        let chip = identity.chip;
        // Both images load before the controller claims the function.
        let prepared = Requests::new(&identity)
            .load(self.firmware)
            .map_err(AttachError::Firmware)?;
        // SAFETY: as above.
        let mut controller = unsafe {
            Controller::new(
                identity,
                self.base,
                self.bytes,
                owner,
                self.resource.clone(),
                self.clock,
            )
        }?;
        if self.polled {
            controller.bound_commands();
        }
        // SAFETY: as above, with the kept domain and page source.
        let installed =
            unsafe { controller.install(self.pages, self.domain.clone(), self.aspm) }.await;
        if installed.is_ok() {
            // The install reset the WLAN subsystem and stopped WFDMA before
            // any ring; one that failed may have done neither.
            self.release_failed();
        }
        match self
            .program(controller, installed, &prepared, address, chip)
            .await
        {
            Ok(up) => Ok(up),
            Err((error, controller)) => {
                if let Some(controller) = controller {
                    self.failed.push(controller);
                }
                Err(error)
            }
        }
    }

    #[allow(
        clippy::result_large_err,
        reason = "a failed bring-up hands back its controller for release after the next reset"
    )]
    async fn program(
        &self,
        mut controller: Native<C>,
        installed: Result<(), bootstrap::Error>,
        prepared: &firmware::Prepared<'_>,
        address: Option<Mac>,
        chip: Chip,
    ) -> Result<BroughtUp<C>, Failed<C>> {
        let steps: Result<_, AttachError> = async {
            installed?;
            controller.boot(prepared).await?;
            let chip_capabilities = controller
                .capabilities()
                .and_then(|report| report.observed().chip_flags())
                .unwrap_or(0);
            // Connac3's request carries none of Connac2's ACPI, power-node or
            // MTCL fields. `__mt7921_mcu_set_clc` sends the platform's flags
            // and each country's MTCL configuration, MT792X_ACPI_MTCL_INVALID
            // without one; no device tree power node exists, so its 6 GHz
            // power type stays zero. The CLC's environment is the OS's
            // `country_ie_env`, ENVIRON_ANY.
            let mtcl = |alpha2| self.sar.mtcl_configuration(alpha2).unwrap_or(u32::MAX);
            // SAFETY: `resource` keeps the function's policy ownership.
            unsafe {
                controller.execute_clc(ClcInputs {
                    alpha2: self.alpha2,
                    environment: ClcEnvironment::Any,
                    chip_capabilities,
                    power_limits_node: false,
                    power_type: 0,
                    acpi_flags: self.sar.flags(),
                    mtcl_configuration: mtcl(self.alpha2),
                    world_mtcl_configuration: mtcl(*b"00"),
                })
            }
            .await?;
            let plan = controller.regulatory_plan(&self.country, &self.sar)?;
            let firmware_domain_unused = controller.firmware_regulatory_domain();
            // SAFETY: the plan resolves the CLC's restrictions, the country
            // and the platform's SAR, and `resource` keeps them.
            unsafe { controller.execute_remaining(plan.inputs()) }.await?;
            // SAFETY: no peer, WTBL or key user exists yet.
            unsafe { controller.initialize_mac() }.await?;
            let channel = plan.default_channel().ok_or(AttachError::NoChannel)?;
            // SAFETY: the programmed domain holds `channel`.
            unsafe { controller.start(channel.band, channel.number as u8, channel.frequency_mhz) }
                .await?;
            let (address, random_address) = match address {
                Some(address) => (address, false),
                None => station_address(
                    controller
                        .capabilities()
                        .and_then(|report| report.observed().mac()),
                    &*self.entropy,
                )
                .ok_or(AttachError::NoAddress)?,
            };
            // `mt7925_add_interface`'s first interface: BSS, OMAC and WMM 0,
            // no band yet (see [`first_interface_band`]), and the broadcast
            // WCID `MT792x_WTBL_RESERVED - 0`.
            let context = Context {
                bss_index: 0,
                omac_index: 0,
                band_index: first_interface_band(chip),
                wmm_index: 0,
                link_index: 0,
                broadcast_wcid: 19,
                address,
            };
            // SAFETY: the first interface of a fresh controller.
            let interface = unsafe { controller.register_interface(context) }.await?;
            Ok((interface, context, firmware_domain_unused, random_address))
        }
        .await;
        let (interface, context, firmware_domain_unused, random_address) = match steps {
            Ok(done) => done,
            Err(error) => return Err((error, Some(controller))),
        };
        // SAFETY: the controller and interface are this requester's, after its
        // completed bootstrap and policy; `resource` keeps their permission.
        let client = unsafe { Client::new(controller, interface) }
            .map_err(|e| (AttachError::Client(e), None))?;
        // cfg80211 applies INDOOR_ONLY only to GO/AP initiation, never to a
        // managed station following its AP (chan.c cfg80211_ir_permissive_chan),
        // so a station on an indoor-only channel joins as on Linux. The model
        // tests of the managed link run under the same environment.
        let managed = ManagedClient::new(client, self.country.clone(), Environment::Indoor)
            .map_err(|error| (AttachError::Policy(error.error), None))?;
        let link = ManagedLink::new(managed, self.pages)
            .map_err(|error| (AttachError::Link(error.error), None))?;
        Ok(BroughtUp {
            link: if self.vector {
                link.with_vector()
            } else {
                link
            },
            interface: context,
            firmware_domain_unused,
            random_address,
        })
    }
}

/// One recovery attempt: the bring-up of the reset function with the
/// station's address, the hardware handed back for the next attempt.
async fn recovery<C: 'static>(
    mut hardware: Hardware<C>,
    address: Mac,
) -> (Hardware<C>, Result<BroughtUp<C>, AttachError>) {
    let result = hardware.attempt(Some(address)).await;
    (hardware, result)
}

/// A running recovery attempt, allocated once when it starts.
type Attempt<C> = Stepped<'static, (Hardware<C>, Result<BroughtUp<C>, AttachError>)>;

/// `mt7925_mac_reset_work`'s chip reset for a lost station, run a bounded
/// step per keeper poll: each attempt resets the WLAN subsystem and brings
/// the function up again with the station's address.
pub struct Recoverer<C: 'static> {
    hardware: Option<Hardware<C>>,
    attempt: Option<Attempt<C>>,
}

impl<C: 'static> Recoverer<C> {
    fn new(mut hardware: Hardware<C>) -> Self {
        hardware.polled = true;
        Self {
            hardware: Some(hardware),
            attempt: None,
        }
    }
}

impl<C: 'static> Recover<MmioBar, MmioQueue, C, &'static dyn PageSource> for Recoverer<C> {
    fn step(&mut self, address: Mac) -> Poll<Result<(Link<C>, Context), String>> {
        if self.attempt.is_none() {
            let Some(hardware) = self.hardware.take() else {
                return Poll::Ready(Err(String::from("MT7925: the recovery lost its hardware")));
            };
            self.attempt = Some(Stepped::new(recovery(hardware, address)));
        }
        let Poll::Ready((hardware, result)) = self.attempt.as_mut().unwrap().step() else {
            return Poll::Pending;
        };
        self.attempt = None;
        self.hardware = Some(hardware);
        Poll::Ready(
            result
                .map(|up| (up.link, up.interface))
                .map_err(|error| format!("{error}")),
        )
    }
}

/// Identify, boot and program the function `pci` names, then register its
/// station interface and keep it connected to `inputs.network`. A failed
/// start comes with its hand-back, which Linux's `remove` also runs after a
/// failed `mt7921_init_work`, unless nothing was started or the function
/// stopped answering. A chip that refused the driver gets it too, where
/// Linux's probe leaves it as it is.
///
/// # Safety
/// [`Controller::new`]'s and [`Controller::install`]'s contracts hold for
/// `base..base + bytes`, `resource` and `domain`, with `inputs.pages` as the
/// page source: `resource` keeps the claimed function and its uncached BAR0
/// mapping, whose interrupts are off. They hold again for each later
/// bring-up, which first resets the WLAN subsystem.
#[allow(
    clippy::result_large_err,
    reason = "a failed attach hands back what returns its chip before a restart"
)]
pub unsafe fn attach<C: 'static>(
    pci: PciIdentity,
    base: NonNull<u8>,
    bytes: usize,
    resource: Arc<C>,
    domain: Arc<dyn DmaDomain>,
    inputs: Inputs,
) -> Result<Attached<C>, (AttachError, Option<HandBack>)> {
    // MT7920 (0x7920) has no Chip and stays refused.
    let Some(identity_chip) = pci.chip() else {
        return Err((AttachError::UnsupportedChip(pci), None));
    };
    let alpha2 = inputs.network.country.unwrap_or(*b"00");
    let country = inputs
        .database
        .select(alpha2)
        .map_err(|error| (AttachError::Country(alpha2, error), None))?;
    let mut hardware = Hardware {
        pci,
        base,
        bytes,
        resource,
        domain,
        firmware: inputs.firmware,
        pages: inputs.pages,
        clock: inputs.clock,
        vector: inputs.vector,
        aspm: inputs.aspm,
        alpha2,
        country: country.clone(),
        sar: inputs.sar,
        entropy: inputs.entropy.clone(),
        failed: Vec::new(),
        polled: false,
        own_refusal: None,
    };
    let hand_back = HandBack {
        chip: identity_chip,
        base,
        bytes,
        owner: hardware.resource.clone(),
        clock: inputs.clock,
        aspm: inputs.aspm,
    };
    // The attach runs the same stepped bring-up a recovery steps through,
    // to completion.
    let up = match block_on(hardware.bring_up(None)) {
        Ok(up) => up,
        Err(error) => {
            let hand_back = (!gone(&error)).then_some(hand_back);
            return Err((error, hand_back));
        }
    };
    let own_refusal = hardware.own_refusal;
    Ok(Attached {
        station: Station::new(
            up.link,
            up.interface,
            country,
            inputs.network,
            inputs.entropy,
            inputs.clock,
        )
        .with_recovery(Box::new(Recoverer::new(hardware))),
        firmware_domain_unused: up.firmware_domain_unused,
        random_address: up.random_address,
        own_refusal,
        hand_back,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::mediatek::identity::Chip;
    extern crate std;
    use stela_driver_base::entropy::EntropyError;

    struct Fixed(u8);
    impl Entropy for Fixed {
        fn fill(&self, output: &mut [u8]) -> Result<(), EntropyError> {
            output.fill(self.0);
            Ok(())
        }
    }
    struct Empty;
    impl Entropy for Empty {
        fn fill(&self, _: &mut [u8]) -> Result<(), EntropyError> {
            Err(EntropyError::Unavailable)
        }
    }

    /// The largest a recovery attempt's state may grow, allocated once per
    /// attempt: a bring-up's awaits keep their locals across steps, and a
    /// change that makes this larger should be seen.
    /// 2584 bytes when this bound was set.
    const RECOVERY_ATTEMPT_BYTES: usize = 4 * 1024;

    #[test]
    fn a_recovery_attempt_is_one_bounded_allocation() {
        let memory = Arc::new(std::sync::Mutex::new(
            super::super::ring::tests::Memory::default(),
        ));
        let firmware: &'static dyn Provider =
            alloc::boxed::Box::leak(alloc::boxed::Box::new(firmware::tests::catalog(
                &firmware::tests::requests(Chip::Mt7925),
                Vec::new(),
                Vec::new(),
            )));
        let hardware = Hardware {
            pci: PciIdentity {
                vendor: 0x14c3,
                device: 0x7925,
                subsystem_vendor: 0,
                subsystem_device: 0,
                revision: 0,
            },
            base: NonNull::dangling(),
            bytes: 0x200000,
            resource: Arc::new(()),
            domain: Arc::new(super::super::ring::tests::Domain(memory)),
            firmware,
            pages: &super::super::ring::tests::Source,
            clock: Clock {
                ticks_per_microsecond: 1,
            },
            vector: false,
            aspm: false,
            alpha2: *b"US",
            country: crate::wifi::regulatory::database::tests::country(),
            sar: Sar::default(),
            entropy: Arc::new(Fixed(1)),
            failed: Vec::new(),
            polled: true,
            own_refusal: None,
        };
        // Never polled: only its size is read.
        let attempt = recovery(hardware, Mac([2, 0, 0, 0, 0, 1]));
        let bytes = core::mem::size_of_val(&attempt);
        assert!(bytes <= RECOVERY_ATTEMPT_BYTES, "{bytes} bytes");
    }

    #[test]
    fn only_the_mt7925_first_interface_is_created_without_a_band() {
        assert_eq!(first_interface_band(Chip::Mt7925), 0xff);
        assert_eq!(first_interface_band(Chip::Mt7921), 0);
        assert_eq!(first_interface_band(Chip::Mt7922), 0);
    }

    #[test]
    fn an_invalid_or_missing_address_becomes_a_random_local_one_as_mt76_does() {
        let good = Mac([0x00, 0x0a, 0xf5, 1, 2, 3]);
        assert_eq!(
            station_address(Some(good), &Fixed(0xff)),
            Some((good, false))
        );
        for reported in [None, Some(Mac([0; 6])), Some(Mac([0x01, 0, 0, 0, 0, 1]))] {
            let (mac, random) = station_address(reported, &Fixed(0xff)).unwrap();
            assert!(random);
            assert_eq!(mac.0, [0xfe, 0xff, 0xff, 0xff, 0xff, 0xff]);
            assert!(!mac.is_multicast() && mac.0[0] & 2 != 0);
        }
        assert_eq!(station_address(None, &Empty), None);
    }

    #[test]
    fn a_failed_bring_up_is_retried_ten_times_unless_the_function_is_gone() {
        let firmware = || AttachError::Bootstrap(bootstrap::Error::FirmwareStatus(1));
        let gone_error = || {
            AttachError::Bootstrap(bootstrap::Error::Control(control::Error::Unavailable {
                address: 0,
            }))
        };
        // Always failing: ten attempts, as MT792x_MCU_INIT_RETRY_COUNT.
        let mut tries = 0;
        assert!(
            block_on(with_retries(async || -> Result<(), _> {
                tries += 1;
                Err(firmware())
            }))
            .is_err()
        );
        assert_eq!(tries, BRING_UP_ATTEMPTS);
        // A later attempt succeeds.
        let mut tries = 0;
        assert_eq!(
            block_on(with_retries(async || {
                tries += 1;
                if tries < 4 {
                    Err(firmware())
                } else {
                    Ok(tries)
                }
            }))
            .unwrap(),
            4
        );
        let refused = AttachError::Bootstrap(bootstrap::Error::Control(
            control::Error::DriverOwnRefused {
                before: control::OwnRefusal {
                    lpctl: 4,
                    misc: 3,
                    aspm: false,
                    found: control::ChipState { lpctl: 0, misc: 3 },
                    rounds: 3,
                },
                step: "driver own after the reset",
                last: 4,
            },
        ));
        // Only the one that stopped answering is not handed back.
        assert!(gone(&gone_error()) && !gone(&refused) && !gone(&firmware()));
        // A function that stopped answering or refused ownership through its
        // resets, or missing inputs, end at once.
        for error in [
            refused,
            gone_error(),
            AttachError::NoChannel,
            AttachError::NoAddress,
        ] {
            let mut error = Some(error);
            let mut tries = 0;
            assert!(
                block_on(with_retries(async || -> Result<(), _> {
                    tries += 1;
                    Err(error.take().unwrap_or_else(firmware))
                }))
                .is_err()
            );
            assert_eq!(tries, 1);
        }
    }

    #[test]
    fn a_refused_ownership_promises_no_cure_and_keeps_its_registers() {
        let refused = AttachError::Bootstrap(bootstrap::Error::Control(
            control::Error::DriverOwnRefused {
                before: control::OwnRefusal {
                    lpctl: 4,
                    misc: 1,
                    aspm: false,
                    found: control::ChipState { lpctl: 0, misc: 1 },
                    rounds: 3,
                },
                step: "driver own after the reset",
                last: 4,
            },
        ));
        let said = alloc::format!("{refused}");
        assert!(said.starts_with(
            "MediaTek bootstrap: Control(DriverOwnRefused { before: OwnRefusal { lpctl: 4, misc: 1"
        ));
        assert!(said.ends_with(OWNERSHIP_REFUSAL));
        assert!(said.contains("The cause is not known"));
        // Any other bootstrap failure is said as it was.
        let other = AttachError::Bootstrap(bootstrap::Error::FirmwareStatus(1));
        assert_eq!(
            alloc::format!("{other}"),
            "MediaTek bootstrap: FirmwareStatus(1)"
        );
    }

    #[test]
    fn an_expired_start_budget_stops_bring_up_retries_and_keeps_the_prior_error() {
        let _virtual = stela_driver_base::test_clock::virtualize();
        let clock = Clock {
            ticks_per_microsecond: 1,
        };
        let budget = stela_driver_base::budget::Budget::start(clock, 1_000).unwrap();
        let mut tries = 0u32;
        let error = block_on(with_retries(async || -> Result<(), _> {
            tries += 1;
            if tries == 2 {
                let _ = clock.wait(60_000_000, || false);
                return Err(AttachError::Bootstrap(bootstrap::Error::FirmwareStatus(42)));
            }
            Err(AttachError::Bootstrap(bootstrap::Error::FirmwareStatus(
                tries,
            )))
        }))
        .unwrap_err();
        assert_eq!(tries, 2);
        assert!(budget.expired().is_some());
        assert!(matches!(
            error,
            AttachError::Bootstrap(bootstrap::Error::FirmwareStatus(42))
        ));
    }
}
