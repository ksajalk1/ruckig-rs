use stm32f4xx_hal::gpio::{gpioa::{PA10, PA8, PA9}, Output, PushPull};

pub struct StepperMotor {
    step_pin: PA8<Output<PushPull>>,
    dir_pin: PA9<Output<PushPull>>,
    enable_pin: PA10<Output<PushPull>>,
    phase: f64,
    pub steps_per_unit: f64,
}

impl StepperMotor {
    pub fn new(
        step_pin: PA8<Output<PushPull>>,
        dir_pin: PA9<Output<PushPull>>,
        mut enable_pin: PA10<Output<PushPull>>,
    ) -> Self {
        // The TMC2209 requires the Enable (EN) pin to be pulled LOW to turn the motor ON.
        enable_pin.set_low();
        Self {
            step_pin,
            dir_pin,
            enable_pin,
            phase: 0.0,
            // 1/8th microstepping = 200 steps * 8 = 1600 pulses per rev.
            steps_per_unit: 1600.0, 
        }
    }

    pub fn enable(&mut self) {
        self.enable_pin.set_low();
    }

    pub fn disable(&mut self) {
        self.enable_pin.set_high();
    }

    /// Evaluates the Digital Differential Analyzer (DDA) loop.
    /// Should be called at a high frequency (e.g. 50kHz).
    pub fn generate_pulses(&mut self, v_target: f64, dt_step: f64) {
        // Calculate how many pulses we need to fire in one second to achieve this velocity.
        let f_step = libm::fabs(v_target) * self.steps_per_unit;

        // Accumulate fractional microsteps based on how much time has passed
        self.phase += f_step * dt_step;

        // When our fractional accumulator exceeds 1.0, it's time to fire a real physical pulse.
        if self.phase >= 1.0 {
            // Subtract 1.0 to keep the fractional remainder (prevents drifting errors over time).
            self.phase -= 1.0;

            // Set the physical DIR pin based on whether our velocity is positive or negative.
            if v_target >= 0.0 {
                self.dir_pin.set_high();
            } else {
                self.dir_pin.set_low();
            }

            // Fire the STEP pulse. 
            // The TMC2209 driver requires the STEP pin to go HIGH, wait a tiny bit, and go LOW.
            self.step_pin.set_high();
            // Delay for ~2.3 microseconds to ensure the driver registers the electrical spike.
            cortex_m::asm::delay(200); 
            self.step_pin.set_low();
        }
    }
}
