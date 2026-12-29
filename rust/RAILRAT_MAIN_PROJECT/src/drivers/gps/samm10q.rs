use embassy_stm32::usart::{
    self,
    Uart,
    RingBufferedUartRx,
    UartTx,
};
use embassy_stm32::mode::Async;


// SAM-M10Q UART defaults: 9600 baud, 8N1, NMEA output
pub const SAM_M10Q_DEFAULT_BAUD: u32 = 9600;
const NMEA_MAX_LEN: usize = 82;
const KNOTS_TO_MPS: f32 = 0.514_444;

#[derive(Debug)]
pub enum SamM10qError {
    Uart(usart::Error),
    InvalidSentence,
    InvalidChecksum,
    NotRmc, // We are using RMC (recommended minimum) only
    BufferOverflow,
}

impl From<usart::Error> for SamM10qError {
    fn from(e: usart::Error) -> Self { Self::Uart(e) }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RmcFix {
    pub fix_valid: bool,
    pub latitude_deg: Option<f64>,  // south negative
    pub longitude_deg: Option<f64>, // west negative
    pub speed_mps: Option<f32>,
    pub course_deg: Option<f32>,
    pub utc_time: Option<(u8, u8, f32)>, // hh, mm, ss.sss
    pub utc_date: Option<(u8, u8, u8)>,  // dd, mm, yy
}

pub struct SamM10q {
    tx: UartTx<'static, Async>,
    rx: RingBufferedUartRx<'static>,
}

impl SamM10q {
    pub fn new(
        uart: Uart<'static, Async>,
        rx_buffer: &'static mut [u8],
    ) -> Self {
        // Panic if default GPS baud can't be configured on the uC UART
        uart.set_baudrate(SAM_M10Q_DEFAULT_BAUD).expect("9600 baud configuration failed");

        let (tx, rx) = uart.split();
        let mut rx = rx.into_ring_buffered(rx_buffer);
        rx.start_uart();

        Self { tx, rx }
    }

    /// Main public interface:
    /// Waits for the next RMC sentence and returns the parsed RmcFix.
    pub async fn read_rmc(&mut self) -> Result<RmcFix, SamM10qError> {
        let mut line = [0u8; NMEA_MAX_LEN];
        loop {
            let len = self.read_line(&mut line).await?;

            // If the error was that the sentence was not RMC, 
            // keep reading until an RMC sentence is received.
            // Otherwise, return the error.
            match parse_nmea_rmc(&line[..len]) {
                Err(SamM10qError::NotRmc) => continue,
                other => return other,
            }
        }
    }

    /// Reads one sentence into buf and returns its length.
    async fn read_line(&mut self, buf: &mut [u8]) -> Result<usize, SamM10qError> {
        let mut byte = [0u8; 1];

        loop {
            // '$' is the beginning character to a sentence
            self.rx.read(&mut byte).await?;
            if byte[0] == b'$' {
                break;
            }
        }

        buf[0] = b'$';
        let mut len = 1;

        loop {
            self.rx.read(&mut byte).await?;
            match byte[0] {
                // newline: end of sentence
                b'\n' => return Ok(len),

                // carriage return: ignore
                b'\r' => {}

                // any other byte
                b => {
                    if len >= buf.len() { 
                        return Err(SamM10qError::BufferOverflow); 
                    }
                    buf[len] = b;
                    len += 1;
                }
            }
        }
    }
}

/// Parses "$xxRMC,...*hh" into an RmcFix.
pub fn parse_nmea_rmc(input: &[u8]) -> Result<RmcFix, SamM10qError> {
    use SamM10qError::*;

    // Use core because no std. convert bytes into str, then map any errors to a SamM10qError.
    // Note that map_err() expects a function, so make a closure/anonymous function that ignores
    // the Utf8Error and returns the expected SamM10qError.
    let s = core::str::from_utf8(input).map_err(|_| InvalidSentence)?.trim_end();
    // let s = core::str::from_utf8(input).map_err(|e: Utf8Error| -> SamM10qError { InvalidSentence })?.trim_end();
    
    // strip_prefix returns Option<&str> if string starts with '$', otherwise None
    let s = s.strip_prefix('$').ok_or(InvalidSentence)?;
    // ok_or converts None into Error and Some into Ok

    // Checksum is separated by '*'
    let (body, checksum_str) = s.split_once('*').ok_or(InvalidSentence)?;

    // Convert hex str into a u8 number
    let checksum = u8::from_str_radix(checksum_str, 16).map_err(|_| InvalidSentence)?;

    // Checksum: XOR ^ every byte between '$' and '*', which should be the same as the checksum.
    // bytes() goes through the string one byte at a time.
    // fold() acculumates the results, starting with 0 and XORing every byte.
    if body.bytes().fold(0u8, |a, b| a ^ b) != checksum { 
        return Err(InvalidChecksum); 
    }

    // Array of 13 empty strings
    let mut f = [""; 13];
    let mut n = 0;

    for part in body.split(',') {
        if n < f.len() { 
            f[n] = part;
        }
        n += 1;
    }
    if !f[0].ends_with("RMC") { // GPRMC, GNRMC...
        return Err(NotRmc);
    } 
    if n < 10 {
        return Err(InvalidSentence);
    }

    // f[0]:  Talker + type (ex: "GNRMC")
    // f[1]:  UTC time in hhmmss.ss
    // f[2]:  Status: 'A' = active/valid, 'V' = void/not valid
    // f[3]:  Latitude in ddmm.mmmm (ex: 29° 39.1234')
    // f[4]:  N or S
    // f[5]:  Longitude in ddmm.mmmm
    // f[6]:  E or W
    // f[7]:  Speed in knots, multiply by 0.51444... to get m/s
    // f[8]:  Course, degrees from true north
    // f[9]:  Date in ddmmyy
    // The fields below are not used.
    // f[10]: Magnetic variation in degrees
    // f[11]: Magnetic variation direction E/W
    // f[12]: Mode: A = autonomous, D = differential, E = estimate (dead reckoning), N = no fix
    // f[13]: Navigational status
    Ok(RmcFix {
        fix_valid: f[2] == "A",
        latitude_deg: coord(f[3], f[4], 2)?,
        longitude_deg: coord(f[5], f[6], 3)?,
        speed_mps: f[7].parse::<f32>().ok().map(|k| k * KNOTS_TO_MPS),
        course_deg: f[8].parse().ok(),
        utc_time: parse_time(f[1]),
        utc_date: parse_date(f[9]),
    })
}

fn coord(v: &str, hemi: &str, deg_len: usize) -> Result<Option<f64>, SamM10qError> {
    if v.is_empty() {
        return Ok(None);
    }
    if v.len() < deg_len + 2 {
        return Err(SamM10qError::InvalidSentence);
    }

    // v[..deg_len] from the start, up to deg_len (exclusive)
    // v[deg_len..] from deg_len to the end
    let deg: f64 = v[..deg_len].parse().map_err(|_| SamM10qError::InvalidSentence)?;
    let min: f64 = v[deg_len..].parse().map_err(|_| SamM10qError::InvalidSentence)?;
    let x = deg + min / 60.0;

    match hemi {
        "N" | "E" => Ok(Some(x)),
        "S" | "W" => Ok(Some(-x)),
        _         => Err(SamM10qError::InvalidSentence),
    }
}

fn parse_time(t: &str) -> Option<(u8, u8, f32)> {
    if t.len() < 6 {
        return None;
    }

    Some((t[0..2].parse().ok()?, t[2..4].parse().ok()?, t[4..].parse().ok()?))
}

fn parse_date(d: &str) -> Option<(u8, u8, u8)> {
    if d.len() != 6 {
        return None;
    }

    Some((d[0..2].parse().ok()?, d[2..4].parse().ok()?, d[4..6].parse().ok()?))
}