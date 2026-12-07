pub mod adapters;
pub mod configuration;
pub mod device;
pub mod devices;
pub mod ethernet;
pub mod flag;
pub mod properties;
pub mod ring;
pub mod usb;
#[cfg(windows)]
pub mod winusb;

pub use adapters::Adapter;
pub use device::Device as GenericDevice;
pub use device::Ethernet as EthernetDevice;
pub use device::Identifier;
pub use device::Location;
pub use device::Usb as UsbDevice;
pub use devices::list_devices;
pub use devices::open;
pub use devices::Configuration;
pub use devices::Device;
pub use devices::Error;
pub use devices::Properties;
pub use devices::Type;
pub use flag::Flag;
pub use ring::Configuration as RingConfiguration;
pub use ring::Overflow as UsbOverflow;
pub use usb::EventLoop as UsbEventLoop;

pub use devices::centuryarks_vga;
pub use devices::inivation_davis346;
pub use devices::inivation_dvxplorer;
pub use devices::lucid_triton;
pub use devices::prophesee_evk1_gen4;
pub use devices::prophesee_evk3_hd;
pub use devices::prophesee_evk4;

pub use bincode;
pub use libc;
pub use libusb1_sys;
pub use neuromorphic_types as types;
pub use rusb;

pub const UDEV_RULES: &str = include_str!("../65-neuromorphic-drivers.rules");

pub fn flag_and_event_loop(
) -> Result<(Flag<Error, UsbOverflow>, std::sync::Arc<UsbEventLoop>), usb::Error> {
    let flag = Flag::new();
    let event_loop = std::sync::Arc::new(UsbEventLoop::new(
        std::time::Duration::from_millis(100),
        flag.clone(),
    )?);
    Ok((flag, event_loop))
}
