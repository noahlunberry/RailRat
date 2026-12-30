// Continuously gets an RMC fix at the SamM10q's default of 1 hz.
// 



use crate::board::GPS;
use crate::drivers::gps::RmcFix;

#[embassy_executor::task]
pub async fn gps_task(mut gps: GPS) {

    loop {
        let res = gps.read_rmc().await;

        // TODO: handle any errors, possibly send a signal
    }
}