//! `--intel-gpu-driver auto|i915|xe` (`options::INTEL_GPU_DRIVER`): which
//! of Linux's two Intel drivers is offered an Intel GPU both of them take.
//!
//! Upstream Linux binds Skylake to Meteor Lake, DG1 and DG2 to i915 by
//! default, and xe takes Tiger Lake to Meteor Lake and DG2 only by its force
//! probe, which marks it experimental there. `auto`, the default, is that
//! choice, and `i915` asks for it by name. `xe` has xe drive such a GPU in
//! place of i915, for a tester whose GPU misbehaves under i915: i915 is told
//! to leave the device (`i915.force_probe=!<id>`, which `i915_pci_probe`
//! refuses before anything else), and xe, which this image force-probes on
//! every device of its table, binds it. A GPU xe does not take (Ice Lake and
//! older) stays i915's.

/// The hand-written `--intel-gpu-driver` choice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Choice {
    /// Upstream Linux's default: i915 where its table holds the GPU, xe
    /// elsewhere and where i915's probe fails.
    #[default]
    Auto,
    /// i915, as `auto` chooses it.
    I915,
    /// xe in place of i915 where xe takes the GPU.
    Xe,
}

impl Choice {
    const NAMES: [(&'static str, Self); 3] =
        [("auto", Self::Auto), ("i915", Self::I915), ("xe", Self::Xe)];

    pub fn parse(word: &str) -> Option<Self> {
        Self::NAMES
            .iter()
            .find(|(name, _)| *name == word)
            .map(|(_, choice)| *choice)
    }

    pub fn name(self) -> &'static str {
        Self::NAMES
            .iter()
            .find(|(_, choice)| *choice == self)
            .map_or("auto", |(name, _)| name)
    }
}

/// Whether xe drives a GPU in place of i915: `choice` is `xe`, i915's table
/// would have i915 bind it (`i915_takes`) and xe takes it (`xe_takes`).
pub fn xe_in_place_of_i915(choice: Choice, i915_takes: bool, xe_takes: bool) -> bool {
    choice == Choice::Xe && i915_takes && xe_takes
}

/// The boot log's line for a GPU at `address` of `platform` that i915
/// would drive when the choice is `xe`: whether xe drives it in its place
/// (`xe_takes`), and so that the log shows the boot ran an experiment.
pub fn line(address: &str, platform: &str, device: u16, xe_takes: bool) -> alloc::string::String {
    if xe_takes {
        alloc::format!(
            "GPU {address}: EXPERIMENTAL --intel-gpu-driver xe: xe drives {platform} in place \
             of i915 (i915.force_probe=!{device:04x}); upstream Linux calls xe experimental on \
             it. Remove the option to go back to i915\n"
        )
    } else {
        alloc::format!(
            "GPU {address}: --intel-gpu-driver xe: xe does not take {platform}, so i915 drives \
             it as without the option\n"
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_choice_parses_and_names_itself() {
        for (word, choice) in [
            ("auto", Choice::Auto),
            ("i915", Choice::I915),
            ("xe", Choice::Xe),
        ] {
            assert_eq!(Choice::parse(word), Some(choice));
            assert_eq!(choice.name(), word);
        }
        for word in ["", "XE", "I915", "xe ", "nouveau", "on"] {
            assert_eq!(Choice::parse(word), None, "{word:?}");
        }
        assert_eq!(Choice::default(), Choice::Auto);
    }

    #[test]
    fn only_xe_on_a_gpu_both_take_moves_it_to_xe() {
        for choice in [Choice::Auto, Choice::I915, Choice::Xe] {
            for i915 in [false, true] {
                for xe in [false, true] {
                    assert_eq!(
                        xe_in_place_of_i915(choice, i915, xe),
                        choice == Choice::Xe && i915 && xe,
                        "{choice:?} {i915} {xe}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_line_says_experimental_and_how_to_go_back() {
        let moved = line("0000:00:02.0", "Meteor Lake", 0x7d55, true);
        assert!(moved.contains("EXPERIMENTAL"), "{moved}");
        assert!(moved.contains("i915.force_probe=!7d55"), "{moved}");
        assert!(moved.contains("Remove the option"), "{moved}");
        let kept = line("0000:00:02.0", "ICELAKE", 0x8a56, false);
        assert!(kept.contains("i915 drives it"), "{kept}");
        assert!(!kept.contains("EXPERIMENTAL"), "{kept}");
    }
}
