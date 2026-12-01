//! Link the hasvk archive members the generated entrypoint table only names
//! weakly.
//!
//! Mesa's generated `anv_device_entrypoints`/`gfx75_device_entrypoints` tables
//! take each generation's entry points through `VK_ENTRY_WEAK`. A weak
//! reference does not pull an archive member, so Gen7.5's query object never
//! reached the image and `vkGetDeviceProcAddr(VK_NULL_HANDLE, "vkCreateQueryPool")`
//! returned null (macOS's Metal layer then panicked in ash). Name one of the
//! object's entry points strongly here; the rest of the object comes with it.

fn main() {
    println!("cargo:rustc-link-arg-bins=/include:gfx75_CreateQueryPool");
}
