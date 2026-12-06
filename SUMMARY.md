# Stambha Haswell Port — Current Status (`haswell-port`)

## 1. Goal

Bring macOS up to a GUI on Stambha on real hardware: a Toshiba i5-4200U with
Intel HD Graphics 4400 (Gen7.5 Haswell, `8086:0a16`), and reach a visible
display. Metal runs through Stambha's Metal-to-Vulkan layer (hasvk); display
output must reach the firmware framebuffer and must not depend on GPU
composition.

## 2. Where it stands

- The macOS guest boots and reaches **WindowServer / MenuBarAgent / Language
  Chooser** (about 290–300 s warm, about 950 s cold).
- The guest keeps presenting tens of frames per second (`presented_60s` in the
  thousands).
- The host screen is still **black** (the cursor does not appear either).
  Depending on the path, an i915 context reset may occur at about 300 s
  (composition through the device copy).

## 3. Display path in the current source

- `engine/display.rs`: `GopScanout` presents DCP frames to the firmware
  framebuffer; `Staged` writes rows into a hidden buffer and flips.
- `engine/gpu/display.rs`: allocates a staging buffer in ordinary RAM, exports
  it as a dma-buf and imports it into the GPU; `read_display_image` gathers the
  working image with the copy engine.
- `metal/device/display.rs`: `ScanoutBuffer` (import plus a native composition
  buffer), `compose_display` / `gather_display` / `read_display_image`.
- `resources/extended_planes.rs`: the device copy of the `&b38` surface,
  `display_copy` / `display_image`, and tracking of the encoded copy.
- `pass_times.rs`: records, per surface, the copy the encode actually wrote.
- Boot `flush`: converts Rgba16Float to BGRA on the CPU (`half_to_f32`), or
  decodes with `xr10_row`.

## 4. Root cause (confirmed)

Haswell has no `bufferDeviceAddress` (`hasvk/anv_device.c`:
`has_a64_buffer_access = ver >= 8 && softpin`, false on Gen7.5). The internal
kernels (`metal_abi.c`: `compose`, `store_texels`, `load_texels`) read and write
through raw `nir_load_global` / `store_global` addresses, which are **no-ops on
Haswell**.

- `load_texels` (encode: working image to IOSurface planes / device copy) cannot
  write.
- So the guest's rendered output never reaches the IOSurface, and no
  display-side workaround can recover it.
- Both the `direct` and `copied` paths end in this kernel.
- The cursor (BGRA), which appeared in earlier boots, came from a different
  path.

## 5. Build and operation

- Build: `./resume-haswell-build.sh` (`cargo xtask gpu nvk --jobs 8` then
  `cargo xtask dist`), with `STELA_VULKAN_INTEL_HASVK=1`.
- Write: replace `EFI/BOOT/BOOTX64.EFI` with
  `target/boot/x86_64-unknown-uefi/release/stela-dist.efi`, and set
  `stela_version` in `EFI/stela/setup.json` to the first 16 hex digits.
- Diagnostics: `./target/release/stambha log <boot.log> -o <out> -y --dry-run`.
  The log is a 16 MiB ring; find `BOOT LOG FILE ... boot=N`.
- `--stop-on-crash` shortens cycles. Stable loaders are kept as
  `target/BOOTX64.EFI.<sha16>.bak`.

## 6. Scope and PR

- Branch `haswell-port`: **27 commits, 68 files (+4266 / -245)**.
- Includes the Mesa patch set, `RESUME_BUILD.md`, and
  `resume-haswell-build.sh`.

## 7. Next work (main line)

1. Port the internal kernels to **descriptor/SSBO addressing**, a runtime
   implementation of the `BUFFER_ADDRESSES` emulation.
2. Turn the plane/device-copy targets into linear storage images and use
   `image_store` / `image_load`.
3. If needed, implement the runtime for the guest's bindless /
   argument-buffer path.
4. Once the encode can write the planes, the existing CPU composer plus
   `GopScanout` should be able to show the UI.
