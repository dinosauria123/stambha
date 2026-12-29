// SPDX-License-Identifier: GPL-2.0-only
//! Explicit controller reset boundaries. DMA remains allocated for the boot;
//! software reservations are released only after all engines acknowledge stop.
//! Probe retry adapts Linux sound/hda/controllers/intel.c and
//! sound/hda/common/controller.c at a804c5742bff224d4cb4d25dd383554d598be32b.
//! Copyright(c) 2004 Intel Corporation
//! Copyright (c) 2004 Takashi Iwai <tiwai@suse.de>
//!                     PeiSen Hou <pshou@realtek.com.tw>
use super::{Controller, Registers};
use crate::{Error, Phase, Timer};

impl<R: Registers, T: Timer> Controller<R, T> {
    /// Stop all streams/command engines, then reset and restart command DMA.
    /// All stream IDs, codec graphs and routes from the old generation become
    /// invalid, even if descriptor indices/tags or codec node numbers recur.
    /// On failed quiescence, buffers/reservations remain pinned and ordinary
    /// operations fail with NeedsReset. A later explicit attempt may recover.
    /// This does not restore PCI/ACPI power, ownership, or codec/OEM routes.
    pub fn reinitialize(&mut self) -> Result<(), Error> {
        self.minimum_guard()?;
        let generation = self
            .token
            .generation
            .checked_add(1)
            .ok_or(Error::NeedsReset)?;
        let shutdown = self.shutdown();
        self.lifecycle_failed = true;
        if let Err(error) = shutdown
            && !self.stopped
        {
            return Err(error);
        }
        // A failed codec amplifier-off readback can still leave every DMA RUN
        // acknowledged off (stopped=true). Reset is its recovery boundary;
        // that codec failure never licenses reuse without this reset.
        // Invalidate public handles now, but keep the original reservations
        // until link/ring reset and kept GPU cleanup both succeed.
        self.token.generation = generation;
        self.corb_wp = 0;
        self.rirb_rp = 0;
        self.codec_mask = 0;
        // A new generation starts from a fresh command transport and codecs.
        self.outstanding = [0; 15];
        self.single_command = false;
        self.allow_bus_reset = false;
        self.response_reset = false;
        self.writes = super::cache::Writes::default();
        self.discovery_ready = false;
        if let Err(error) = self.initialize() {
            if self.first_effect_error().is_none() && self.reset_cleanup_error.is_none() {
                // Preserve the original failure and any distinct shutdown
                // failure in this same retained controller graph.
                self.reset_cleanup_error = self.shutdown().err();
            }
            return Err(error);
        }
        // CRST disabled codec unsolicited state and the controller
        // gate; old tags/events cannot authorize the new reset generation.
        self.unsolicited = super::unsolicited::State::new();
        // New command epoch is live only after link/ring reset. Failed
        // HDMI teardown keeps original owners and requires another reset.
        self.command_poisoned = false;
        self.lifecycle_failed = false;
        self.stopped = false;
        if let Err(error) = self.retire_hdmi_after_reset() {
            self.lifecycle_failed = true;
            self.routing_failed = true;
            return Err(error);
        }
        for stream in &mut self.streams {
            *stream = None;
        }
        self.routes.clear();
        self.codec_controls.clear();
        self.converter_bindings.clear();
        self.realtek_codecs.clear();
        self.conexant_codecs.clear();
        self.sigmatel_codecs.clear();
        self.cirrus_codecs.clear();
        self.command_poisoned = false;
        self.routing_failed = false;
        self.lifecycle_failed = false;
        self.stopped = false;
        Ok(())
    }
}

/// Discovery budget selected from the controller identity. Retry is an
/// explicit pre-stream operation, never a hidden recovery of live DMA/routes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ProbePolicy {
    #[default]
    Once,
    /// Total attempts (1..=60), with a delay (1..=1_000_000us) before each retry.
    /// AMD's source-backed policy uses 60 attempts spaced 1_000_000us apart.
    Retry { attempts: u8, delay_us: u32 },
}
impl ProbePolicy {
    pub(super) fn budget(self) -> Result<(u8, u32), Error> {
        match self {
            Self::Once => Ok((1, 0)),
            Self::Retry { attempts, delay_us }
                if (1..=60).contains(&attempts) && (1..=1_000_000).contains(&delay_us) =>
            {
                Ok((attempts, delay_us))
            }
            _ => Err(Error::InvalidConfiguration),
        }
    }
}

/// The attempts a controller with a retry budget gets when its link reports
/// codecs and none of them answers its first command, at most that budget.
///
/// Linux gives such a codec up at once too, but only after it listened for
/// the one answer up to three times a second (`azx_rirb_get_response`:
/// interrupts, polling, then without MSI). This transport only polls, so one
/// second was all the codec had: on a MECHREVO Jiaolong 16 Pro (AMD
/// 1022:15e3, a Conexant codec) that lost the sound of a whole boot, and the
/// boot before had the answer at once. Here each further second follows a
/// link reset and asks again, which also covers a command that was lost.
const SILENT_ATTEMPTS: u8 = 3;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CodecFailure {
    /// One-based attempt and the codec address that failed enumeration.
    pub attempt: u8,
    pub address: u8,
    pub error: Error,
}

/// Only graphs from the final, usable reset generation are returned. Failures
/// from earlier attempts and rejected codecs remain visible to the caller.
#[derive(Clone, Debug)]
pub struct CodecDiscovery {
    pub attempts: u8,
    pub codecs: alloc::vec::Vec<super::CodecGraph>,
    pub failures: alloc::vec::Vec<CodecFailure>,
}

#[derive(Clone, Debug)]
pub struct DiscoveryFailure {
    /// Completed discovery attempts; 0 for preflight or an initial refusal.
    pub attempts: u8,
    /// Final discovery or reset/quiescence error. No empty successful result.
    pub error: Error,
    pub failures: alloc::vec::Vec<CodecFailure>,
}

impl<R: Registers, T: Timer> Controller<R, T> {
    /// Enumerate the advertised codecs before any stream has been allocated.
    /// At least one standard audio graph and a healthy command transport are
    /// required. Codec-specific failures are held even on partial success.
    /// Each retry delays, then fully reinitializes the link and command rings;
    /// timed-out/ambiguous responses are never followed by another unsafe verb.
    /// A retry follows while a codec is reported and answers its vendor ID,
    /// and up to [`SILENT_ATTEMPTS`] in all where every reported codec left
    /// that unanswered; a controller with no codec costs one attempt and no
    /// delay.
    /// This adapts the bounded retry in Linux intel.c::azx_probe_continue and
    /// common/controller.c::azx_codec_configure; vendor/OEM codec configuration
    /// and analog route success remain separate explicit operations.
    pub fn discover_codecs(&mut self) -> Result<CodecDiscovery, DiscoveryFailure> {
        let mut failures = alloc::vec::Vec::new();
        let preflight = (|| {
            self.minimum_guard()?;
            let budget = self.config.probe_policy.budget()?;
            if self.lifecycle_failed || self.command_poisoned || self.routing_failed {
                return Err(Error::NeedsReset);
            }
            if self.stopped {
                return Err(Error::Shutdown);
            }
            if self.streams.iter().any(Option::is_some)
                || !self.routes.is_empty()
                || !self.codec_controls.is_empty()
            {
                return Err(Error::StreamsAllocated);
            }
            Ok(budget)
        })();
        let (limit, delay_us) = preflight.map_err(|error| DiscoveryFailure {
            attempts: 0,
            error,
            failures: alloc::vec::Vec::new(),
        })?;
        self.discovery_ready = false;
        for attempt in 1..=limit {
            let mut codecs = alloc::vec::Vec::new();
            // A codec the link no longer reports after a reset is the one
            // that failed before it.
            let mut error = failures
                .last()
                .map_or(Error::CodecAbsent, |failure: &CodecFailure| failure.error);
            let mut silent = false;
            for address in 0..15 {
                if self.codec_mask & (1 << address) == 0 {
                    continue;
                }
                // azx_probe_codecs: a slot whose vendor ID never answers is
                // disabled, and the chip reset back to sanity.
                if let Err(fault) = self.probe_codec(address) {
                    error = fault;
                    failures.push(CodecFailure {
                        attempt,
                        address,
                        error: fault,
                    });
                    silent |= fault == Error::Timeout(Phase::Verb);
                    self.codec_mask &= !(1 << address);
                    if self.codec_mask == 0 || self.command_poisoned {
                        break;
                    }
                    if let Err(error) = self.reset_chip() {
                        return Err(DiscoveryFailure {
                            attempts: attempt,
                            error,
                            failures,
                        });
                    }
                    continue;
                }
                match self.enumerate_codec(address) {
                    Ok(graph) => codecs.push(graph),
                    Err(fault) => {
                        error = fault;
                        failures.push(CodecFailure {
                            attempt,
                            address,
                            error: fault,
                        });
                    }
                }
                if self.command_poisoned {
                    break;
                }
            }
            if !codecs.is_empty() && !self.command_poisoned {
                self.discovery_ready = true;
                return Ok(CodecDiscovery {
                    attempts: attempt,
                    codecs,
                    failures,
                });
            }
            // azx_probe_continue retries azx_codec_configure only while
            // bus->codec_mask names a codec: none reported, or none left
            // once those with no usable ID were dropped, is final at once.
            // One that did not answer at all is asked again.
            let again = self.codec_mask != 0 || (silent && attempt < SILENT_ATTEMPTS);
            if attempt == limit || !again {
                return Err(DiscoveryFailure {
                    attempts: attempt,
                    error,
                    failures,
                });
            }
            self.delay(u64::from(delay_us))
                .map_err(|error| DiscoveryFailure {
                    attempts: attempt,
                    error,
                    failures: core::mem::take(&mut failures),
                })?;
            if let Err(error) = self.reinitialize() {
                return Err(DiscoveryFailure {
                    attempts: attempt,
                    error,
                    failures,
                });
            }
        }
        unreachable!("validated discovery budget is nonzero")
    }
}
