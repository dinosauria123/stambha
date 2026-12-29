//! Native PC platform services. CPU/root adapters install their capabilities.

#[cfg(feature = "native-acpi")]
pub mod ac;
#[cfg(feature = "native-acpi")]
pub mod acpi;
#[cfg(feature = "native-acpi")]
pub mod asus_wmi;
#[cfg(feature = "native-acpi")]
pub mod battery;
#[cfg(feature = "native-acpi")]
pub mod button;
pub mod ec;
pub mod ec_smbus;
pub mod image;
#[cfg(feature = "native-acpi")]
pub mod lid;
#[cfg(feature = "native-acpi")]
pub mod nvidia_wmi_ec;
pub mod power_relay;
pub mod power_snapshot;
pub mod sbs;
pub mod wait;
pub mod work;
