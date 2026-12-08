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
- `engine/gpu/display.rs`: `compose_framebuffer` starts a read of the display's
  working image into host-cached memory through the same GPU copy a managed
  texture's `getBytes` takes; the CPU decodes the rows once it completes. A
  non-presenting probe reads it and logs `probe=true` pixels while the CPU
  composer stays on screen.
- `metal/device/display.rs`: `ScanoutBuffer` (import plus a native composition
  buffer), `compose_display` / `gather_display`, and
  `begin_display_read_back`, which reads the working image by the
  `getBytes` path rather than `copy_texture_to_buffer` on the display queue.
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

- Phase 1 (done): the display read-back now takes the managed-texture
  `getBytes` path on the read-back queue, and a self-made pattern reads back
  exactly in a working image of the two-plane form. No
  `copy_texture_to_buffer` remains on the display queue.
- Phase 2 (started): a non-presenting probe reads the display working image
  every so often and logs `nonblack` pixels while the CPU composer stays on
  screen. A non-black result locates the problem in the display copy; black
  moves on to fragment/vertex instrumentation.
- Boot 169 found a separate blocker: WindowServer exhausted the 118 storage
  image descriptors (`storage=113+5/118`) creating a 10-level texture, and
  the guest panicked (black screen, backlight off). Textures that did not
  explicitly request `SHADER_WRITE` now take only their base-level storage
  view, leaving the level count to explicit storage textures.
- Boot 170: the descriptor OOM is gone and the boot ran 8142 s without a
  panic, but WindowServer closes its GPU connection at 580 s after
  3840x2159 `Managed` textures (~100 MB CPU copies) defer and a pipeline job
  stalls for 25 s; hasvk also logs 126 storage-format warnings. The working
  image stays black. Image memory of 32 MiB or more is now allocated in the
  call's turn instead of as a job that holds the compile lock.
- Boot 171: the 4K deferral and job stall are gone, but sampled image
  descriptors ran out (75 of 76) as the Language Chooser made 3840x5xx
  strips; WindowServer and the chooser closed and the guest panicked at
  530 s. The heap now gives sampled images 88 slots, taken from the unused
  sampler and texel-buffer slots.
- Boot 172: the sampled OOM is gone and the boot ran at least 1036 s without
  a panic, but `GPU JOB STALLED operation=0x301` remains: a pipeline compile
  job runs for 50–100 s or more (`ran_us=49676024`, `slices=4017`) while the
  guest PE takes no interrupt, so WindowServer times out and restarts (257,
  329, 458, 531, 608, 705, 844, 1030 s). The working image stays black.
- Boot 174: `ELK FS fixed_frag_lph_cpf took 166672 ms (postprocess 6606,
  v8 160009)`; NIR is 5–6 s but the v8 backend is 150–172 s. Capping the
  optimize loop and one scheduler did not shorten it. WindowServer keeps
  reconnecting; probes stay black. `run_fs` now logs `nir_to_elk`,
  `optimize` and `allocate_registers` separately.
- Boot 175: the 158 s is `optimize 49952` plus `registers 107833`; `nir_to_elk`
  is only 0.5 s. The fixed-fragment shader now runs at most two optimize
  iterations and uses the trivial register allocator, which either fits the
  GRF file (fast) or fails at once.
- Boot 176: the trivial allocator works (registers 1.1–1.3 s), but ELK IR
  optimization still takes 20–53 s; WindowServer reconnects at 254/318 s and
  the guest panics at 320 s. The fixed-fragment shader now skips the ELK IR
  optimization loop entirely and runs only the required lowerings.
- Boot 177: skipping the optimization loop still leaves
  `optimize 97758 ms` in required lowering; the job holds CPU 2 and the guest
  panics at 345 s with `WDT timeout: CPU 2 failed to respond`. The generic Vfx
  shader is enormous (`host_memory.rs`: 42,529 NAK instructions). The next
  candidates are pinning the job to the boot CPU, a fallback shader, or
  letting the compile finish and cache after its caller closes.
- The parked job now runs only on the boot CPU, so a guest PE is not held
  out of its guest. A closed connection keeps one queued compiler job (never
  a backend image/buffer job) so the generic Vfx compile can finish and cache
  for the reconnect. The ELK optimization skip was reverted.
- Boot 178: the WDT timeout is gone, but WindowServer closes its connection
  at 240 s and the guest panics at 242 s with no panic header; no slow ELK
  compile ran and GPU jobs took about a second. Keeping the queued compiler
  job is the likely cause, so that part was reverted; only the boot-CPU
  placement remains.
- Boot 179: no WDT timeout and no panic; the boot CPU ran the generic Vfx
  compile to completion in 173 s and `pipeline.bin` was written at 519 s
  (`compiles=16`). WindowServer still reconnected at 251/312/373/423/472/517 s
  and the guest restarted at 531 s. The next boot may restore the cached
  shader instead of recompiling it.
- Boot 180: the cache did not restore the fixed shader (`restored=6/18`), and
  the 181 s compile ran again. WindowServer reconnected at 250/311/372/431/477 s
  and the guest panicked at 483 s with no header; probes stayed at 0. The
  remaining option is a fallback shader for `fixed_frag_lph_cpf`.
- The fallback replaces that shader's NIR with a minimal fragment shader that
  stores magenta at location 0. Pipeline creation should now be quick; a
  non-black probe would prove the display path, while the rendered content is
  intentionally wrong.
- Boot 181: the fallback removed the 180 s compile and the boot ran to 530 s
  without a panic; probes ran 14 times from 464 s but all were `nonblack=0`.
  The magenta fallback does not reach the display working image, so every
  fragment shader is now replaced with magenta to test the main layer's
  fragment output path.
- Boot 182: with every fragment shader magenta, the probes are
  `nonblack=66048`, `SCANOUT present` is `nonblack=66048`, and the DCP surface
  word is `0x0000ffff` with `nonzero=256/256`. Color now reaches the display
  surface, but the screen is gray vertical stripes: a channel/format/stride
  mismatch between the working image, the CPU decode and the scanout.
- Pixel diagnostics now log the working image's half-float bits
  (`GPU READ PIXEL ... r=0x... g=0x... b=0x...`) and the CPU-composed BGRA
  (`SCANOUT PIXEL ... bgra=[...]`) for the first pixels of the first rows.
- Boot 183: `SCANOUT PIXEL` already alternates blue `[255,0,0,255]` and white
  `[255,255,255,255]` column by column, so the stripes are made in the CPU
  composer / `xr10_row` decode, before the firmware framebuffer. The working
  image dump missed the first completed probe (`n=4`); it now logs `n <= 8`.
- Boot 184: the working image itself is not magenta:
  `GPU READ PIXEL x=0 r=0x0000 g=0x3f80 b=0x0000 a=0x0000`, and odd columns
  have `a=0x3f80`. The fragment fallback therefore does not write this
  surface (a compute/encode path), or the probe reads the mirror array layer
  rather than the rendered one; the CPU stripes decode that green/alpha
  pattern.
- The probe now logs `display_image`'s `base_layer`, `layers` and `extent`,
  to tell the rendered layer from the mirror/encoded layer.
- Boot 185: the raw texel halves are `g=0x3f80` (1.875, not magenta) with the
  alpha alternating 0/1 per column, and `half_to_f32` had a broken exponent
  shift, so the decoded `first` was wrong. The decode is fixed.
- The probe also chose the first COLOR `tested_copy`, which can be the
  R32Uint framebuffer-read copy rather than the RGBA16F working image; a
  `working` flag now selects only the image `extended_working` created. The
  probe logs attachment views and every texture over the surface (views,
  COLOR copies, working images), and `GPU DCP SURFACE` now logs the plane's
  first four words, size and stride.
- Boot 186: the probe reads the right working image (`texture=10 views=1
  working=Some(R16G16B16A16Sfloat)`), but its texels are
  `(0, 1.875, 0, 0/1.875)` — the bits of the fallback's magenta constant
  `0x3f800000` split into two halves, so the immediate was stored without a
  f32→f16 conversion. The plane's words `0x0000ffff/0xffffffff` are the same
  magenta written as RGBA16_UNORM. The fallback now computes the fill from
  `gl_FragCoord` (a runtime value) so the store must convert.
  `0079-runtime-fill-for.patch`.
- Boot 187: the screen changed from 1-pixel stripes to broad vertical colour
  bands, so the fragment output reaches the display. The working image bytes
  read as RGBA32F are exactly the runtime gradient: texel 0 is
  `(1, 0, 1, 1)` and texel 1 is `(1.00098, 0.00098, 1.00098, 1.00098)`.
  The working image is therefore actually `R32G32B32A32_SFLOAT` (16 bytes a
  texel), not the RGBA16F the log assumed; the read-back now uses the image's
  real format and decodes 16-byte texels as full floats.
- Boot 188: reading the raw bytes with the real 16-byte layout shows the
  runtime gradient exactly (texel 0 `(1,0,1,1)`, texel 1
  `(1.00098,0.00098,1.00098,1.00098)`), so Haswell's render target write
  stores 32-bit components although the image was declared RGBA16F. The
  working image, its attachment view and the extended-plane pipeline format
  are now RGBA32F, and the texel kernels read and write its four 32-bit
  channel components as floats.
- Boot 189: the probe reads the real content: `working=Some(R32G32B32A32Sfloat)`,
  `texel=16`, texels 0..3 are `(1,0,1,1)` then the runtime gradient, and the
  probe's first pixel is `[255,0,255,255]` (magenta). The encode writes the
  device copy (`copy=true`), but the CPU composer reads stale guest plane
  words (`0x0000ffff...`), because Haswell's raw stores do not reach guest
  RAM. The screen is the firmware framebuffer, so the GPU-composition path
  is unused. The flush now presents the working image itself every 5 s,
  bypassing the plane/CPU composition; the cursor layer is not composed on
  that path yet.
- Boot 190: the screen shows the working image in a 5 s flash (the repeating
  gradient is the diagnostic fill drawn per guest tile, so `gl_FragCoord`
  restarts each tile). The present now runs at 10 Hz, the stale CPU
  composition no longer replaces the frame, and the fill is a solid magenta
  immediate again (the working image is 32-bit, so it no longer splits).
- Boot 191: a solid magenta screen confirms the working-image path. The
  diagnostic fallback is removed, so the guest's real fragment shaders
  compile and their output is presented through the same path. The cursor
  layer is still not composed on this path.
- Boot 192: without the fallback the ~42k-instruction `fixed_frag_lph_cpf`
  compile runs again (`0x301` held over 30 s), and the 10 Hz 16 MiB
  read-back competes with it for the boot CPU; WindowServer dies and the
  boot stops near 400 s. The read-back is now 1 Hz so the compile can run.
- Boot 193: the 1 Hz change lets `fixed_frag_lph_cpf` finish (36.5 s of GPU
  work), but WindowServer's real shaders exhaust the **sampler** heap at
  27 + 20 of 28, so the kernel panics (no panic header) and Stela powers off
  (black, backlight off). The heap is rebalanced to `[88, 88, 58, 2, 2]`:
  storage images give up entries the boot does not use (3 of 118), and
  samplers get 58.
- Boot 194: the sampler fix holds, but the real `fixed_frag_lph_cpf` compile
  takes ~37 s of GPU work and the guest's watchdog fires (`WDT timeout: CPU 2
  failed to respond`). Only that shader is replaced by the magenta fallback
  again; every other fragment shader is the guest's own.
- Boot 195: no panic and the backlight stays on, but the screen is black.
  The guest plane is zero (`nonzero=0/256`) and the display pass clears the
  working image to `[0,0,0,0]`. Mesa logs `Bound a image to a descriptor ...
  does not have a corresponding SPIR-V format enum` repeatedly: the 32-bit
  working image's raw uint view is read as a storage image by the guest
  shaders, which no longer matches what they expect. The present log now
  prints the first 40 frames' decoded first pixel.
- Boot 196: the working image is still black (`nonblack=0`) and the boot
  black-outs around 180-300 s because WindowServer runs out of **storage
  image** descriptors (87 + 4 of 88) after the sampler rebalance. The heap
  is now `[78, 106, 50, 2, 2]` (storage 106, samplers 50, sampled 78).
- Boot 197: the descriptor heaps hold, with no panic and no WDT, but the
  working image stays fully black. Mesa logs `Bound a image to a descriptor
  ... does not have a corresponding SPIR-V format enum` repeatedly, so the
  real shaders' draws are rejected. The 32-bit working image's raw view no
  longer matches the storage-image form the guest's shaders expect. The
  solid magenta fallback is restored for a stable display until that form is
  fixed in hasvk.
- A size-budget fallback replaces only fragment shaders above 12000 NIR
  instructions (and `fixed_frag_lph_cpf`) with the magenta fill; every
  smaller shader compiles as the guest wrote it. The log names each set-aside
  shader, so the threshold can be tuned.
- Boot 198: the stable fallback build shows a full magenta screen at 367 s
  with no panic, confirming the display path and a usable baseline.
- Upstream v0.6.5 is merged into `haswell-wip`: it brings the background /
  set-aside long pipeline compiles (the fix for the 30 s compile stall that
  tripped WindowServer's watchdog), backlight properties, and the session
  diagnostics. The local Haswell changes (32-bit working images, direct
  working-image presentation, descriptor heap rebalance, backlight power,
  fault diagnostics) are kept.
- The merged tree builds as 0.6.5 (`e5a4177375ae53f0` on the stick). The next
  test is to drop the magenta fallback again: 0.6.5 sets a second long
  pipeline compile aside and backgrounds compiles, which may keep the
  WindowServer watchdog from firing where 0.6.2 did not.

The encode/kernel port remains the main line:

1. Port the internal kernels to **descriptor/SSBO addressing**, a runtime
   implementation of the `BUFFER_ADDRESSES` emulation.
2. Turn the plane/device-copy targets into linear storage images and use
   `image_store` / `image_load`.
3. If needed, implement the runtime for the guest's bindless /
   argument-buffer path.
4. Once the encode can write the planes, the existing CPU composer plus
   `GopScanout` should be able to show the UI.

## Haswell display bring-up: where it stands (2026-12-09)

The display path works end to end when the diagnostic fallback fills every
fragment shader with magenta: the working image of IOSurface `surface=11`,
texture `10` (`R32G32B32A32Sfloat`, 1366x768, layer 0) is read back by the
GPU on the read-back queue and presented. Boot 198/199 showed that solid
magenta at ~367-389 s with no panic.

With the real fragment shaders the same storage stays black. The only
fragment shaders WindowServer compiles are:

- `fixed_frag_lph_cpf` - Core Animation's generic Vfx compositor, ~42k
  instructions; ELK needs ~37 s for it on Haswell.
- `attachment_clear_frag_lph` - attachment clears.
- `BLORP-clear` / `BLORP-copy` - Mesa internal.
- `SimpleTextureFragment` - a texture blit.

So the UI is drawn by `fixed_frag_lph_cpf`. Setting it aside (magenta) leaves
the display storage black, which proves the composite does not write the
storage through any other shader. Running it for real means surviving the
single 37 s compile:

- Letting the background compile run on an AP trips XNU's
  `AppleARMWatchDogTimer` (`WDT timeout: CPU N failed to respond`).
- Pinning every queued job to the boot CPU removes the CPU WDT, but the jobs
  then never run (`GPU JOBS waiting=true ran=0`), WindowServer crashes ~14
  times, and its userspace watchdog panics after 120 s.

The stable baseline is therefore the 0.6.5 build with the global magenta
fallback (no long compile), the working-image presentation, the 1 s probe,
the descriptor heap `[78,78,78,2,2]` and the restored `stela.cfg`. Boot 198
ran 26 minutes with WindowServer, MenuBarAgent, Language Chooser and
VTDecoderXPCService alive and no panic.

Next, in order:

1. Let the single `fixed_frag_lph_cpf` compile finish on the boot CPU while
   the APs keep taking all other jobs (pin only the long compile, not every
   queued job), or give AP slices a minimum pause so the guest can check in.
2. Cache the compiled pipeline so the 37 s is paid once per shader, not per
   boot (the Metal binary archive / Mesa pipeline cache).
3. Fix the `NonReadable` storage-image bindings (`VkFormat` 0 in hasvk's
   report) that the real shaders hit.
