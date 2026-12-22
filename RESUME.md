# Resume notes

Where the work stands, for a new session. The repository and the pushed
branches carry the changes; this only names them.

## Tree

- Branch `haswell-wip`, latest commit `ed78716fa`, pushed to
  `dinosauria123/stambha`.
- Patches `third_party/patches/mesa/0141`..`0149` are the Mesa-side record of
  this session's work; the Mesa submodule's working tree holds them.
- Reference trees, kept apart from this one: `/home/dino/stambha-0.6.7-beta2`
  and `/home/dino/stambha-0.6.7-beta3` (clones of the public tags).

## Done in the last session

- Compile time of the huge fixed-fragment shader: 131-168 s to 36-85 s
  (register allocation alone 102-119 s to 9-27 s), by batched spilling, a
  sweep for the live-range interference, one scan for the spill choices, an
  adjacency bitset bounded past 16384 nodes, a NIR iteration cap and
  optimization trims for the huge shader.
- Two job slices run at once (one of the queue's, one set aside) on stacks of
  their own.
- A submission the kernel driver never took is sent again rather than losing
  the device (from 0.6.7-beta.2).
- The boot's NIR cache keeps 64 MiB; a kernel upload whose state pool has no
  room fails instead of faulting the host.
- CodeRabbit findings on PR 3 fixed: #1 version aliases, #2 half rounding,
  #3 descriptor-null retry, #4 withdrawn allocation record, #5 import
  DEVICE_ADDRESS flag, #6 address probe binding, #8 device loss announced
  once, and the compile stack kept until its job is stored again.

## Open

- #7 `pipeline.rs:809`: an ordinary XR10 texture is half-float backed, but
  the storage metadata and planar kernels assume the full-float
  `extended_working` image that only tracked IOSurfaces have. Needs the
  backing kind carried into the pipeline metadata and the planar conversion
  skipped when both plane buffers are zero.
- #10: the detail at `third_party/patches/mesa/0246-gen7-ctx-wa-masked.patch`
  line 52.
- #9 is judged addressed: the Gen7 context workarounds are implemented by
  0246.
- The macOS UI still does not appear: the guest draws almost no UI content
  (the display, varying and overwrite paths are ruled out), and WindowServer
  restarts. The last evidence: `SCANOUT GRID` empty but for the cursor.

## Build

```sh
export PATH="$HOME/.cargo/bin:$PATH"
export STELA_VULKAN_AMD=1 STELA_VULKAN_INTEL_HASVK=1

# After a Mesa change (also writes target/gpu/nvk's archives):
cargo xtask gpu nvk

# Then the image:
cargo build --locked --release \
  --manifest-path crates/stela-boot/Cargo.toml \
  --target x86_64-unknown-uefi --target-dir target/boot \
  --features nvk,amdgpu,intel

llvm-objcopy-20 --strip-debug \
  target/boot/x86_64-unknown-uefi/release/stela.efi BOOTX64.EFI
```

Write `BOOTX64.EFI` to the stick's `EFI/EFI/BOOT/` (or `EFI/BOOT/`), set
`setup.json`'s `stela_version` to the first 16 hex digits of its SHA-256 and
`stela_release` to `0.6.6`, validate the JSON, `sync`, and unmount.

Gates: `cargo fmt --manifest-path crates/stela-boot/Cargo.toml -- --check`
and `cargo test -p stela-driver-gpu --locked --features metal --lib`
(832 tests; `aligned_copies` fails already on this host).

## Pull requests

- Fork `dinosauria123/stambha`: drafts #2, #3, #4 (100, 100, 81 files).
- Upstream `garvitsurana271/stambha`: #129, #130, #131 from the same
  branches.
- The fork's `main` follows upstream; the old one is `main-0.6.6-fork`.
- CodeRabbit reviews in English (`.coderabbit.yaml` on the fork's `main`).
  The split heads are not updated with the latest fixes (the 100-file limit
  makes the full branch unreviewable), so its threads on those PRs show the
  replies but not the fixes.
