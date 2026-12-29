// Assign hardware in this file.
// NOTE: do not use TIM2, as it is used for Embassy's time driver (in Cargo.toml)

use embassy_stm32::peripherals;
use crate::drivers;


pub type DriveMotor = drivers::L298N<peripherals::TIM3>;
pub type DriveEncoder = drivers::JGB37_520B<peripherals::/* TIM */>;

pub type LiDAR = drivers::Rplidar<peripherals::/* TIM */>;
pub type GPS = drivers::SamM10q;