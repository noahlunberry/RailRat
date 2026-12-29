use embassy_stm32::{
    timer::{
        GeneralInstance4Channel,
        // QEI enables encoder mode on a timer. 
        // Every encoder pulse increments a timer counter with no CPU overhead.
        qei::Qei,
    },
};
use embassy_time::Instant;

// The JGB37-520B's encoder uses the Hall Effect to generate discrete pulses. 
// There are two pulses that are each 90 degrees out of phase, used to determine speed and direction.
// Call them A and B. Each signal pulses 11 times every motor rotation.
// 
// Embassy uses the STM32's QEI x4 quadrature mode by default. This means that the timer increments
// for every edge from A and B. This equals four increments for every period.
// A period starts with a rising edge of A and ends with the next falling edge of B.


// Obtained from the JGB37-520B (178 RPM) datasheet.
const GEAR_RATIO: f32 = 56.0;

// This number and other useful info about the encoder can be found here:
// https://www.aslongdcmotor.com/sale-14416958-aslong-jgb37-520b-encoder-geared-motor-industrial-dc-geared-motors-960rpm.html
const PULSES_PER_MOTOR_REV: f32 = 11.0;

const QEI_COUNTS_PER_CYCLE: f32 = 4.0;
const TICKS_PER_WHEEL_REV: f32 = PULSES_PER_MOTOR_REV * QEI_COUNTS_PER_CYCLE * GEAR_RATIO;


pub struct MotorEncoder<Timer>
where
    Timer: GeneralInstance4Channel,
{
    qei: Qei<'static, Timer>,
    wheel_circumference_mm: f32,

    previous_count: u16,
    previous_time: Instant,

    position_ticks: i64,
    velocity_mmps: f32,
}


impl<Timer> MotorEncoder<Timer>
where
    Timer: GeneralInstance4Channel,
{

    pub fn new(
        qei: Qei<'static, Timer>,
        wheel_circumference_mm: f32,
    ) -> Self {
        assert!(wheel_circumference_mm > 0.0);

        let previous_count = qei.count();

        Self {
            qei,
            wheel_circumference_mm,
            previous_count,
            previous_time: Instant::now(),
            position_ticks: 0,
            velocity_mmps: 0.0,
        }
    }


    pub fn update(&mut self) {
        let current_count = self.qei.count();
        let current_time = Instant::now();

        // Handle 16-bit counter wraparound by using wrapping_sub() rather than the - operator.
        let delta_ticks = current_count.wrapping_sub(self.previous_count) as i16;

        let delta_time = ((current_time - self.previous_time).as_micros() as f32) / 1_000_000.0;

        if delta_time <= 0.0 {
            return;
        }

        self.position_ticks += delta_ticks as i64;

        self.previous_count = current_count;
        self.previous_time = current_time;

        let rps = (delta_ticks as f32) / TICKS_PER_WHEEL_REV / delta_time;

        self.velocity_mmps = rps * self.wheel_circumference_mm;
    }


    pub fn velocity_mmps(&self) -> f32 {
        self.velocity_mmps
    }


    pub fn position_ticks(&self) -> i64 {
        self.position_ticks
    }


    pub fn position_revolutions(&self) -> f32 {
        self.position_ticks as f32 / TICKS_PER_WHEEL_REV
    }


    pub fn position_mm(&self) -> f32 {
        self.position_revolutions() * self.wheel_circumference_mm
    }


    pub fn reset(&mut self) {
        self.position_ticks = 0;
        self.velocity_mmps = 0.0;

        self.previous_count = self.qei.count();
        self.previous_time = Instant::now();
    }
}