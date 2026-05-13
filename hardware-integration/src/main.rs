#![no_std]
#![no_main]

mod sensor;
mod stepper;
mod telemetry;

use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;
use defmt_rtt as _;
use panic_probe as _;

defmt::timestamp!("{=u32:us}", 0);

use ruckig_rs::{KinematicLimits, KinematicState, Ruckig};
use stm32f4xx_hal::{pac, prelude::*, rcc::Config};

use sensor::VibrationFilter;
use stepper::StepperMotor;
use telemetry::{LogPoint, Logger};

#[entry]
fn main() -> ! {
    let mut dp = pac::Peripherals::take().unwrap();
    let mut cp = cortex_m::Peripherals::take().unwrap();

    // 1. Enable the DWT (Data Watchpoint and Trace) Cycle Counter for WCET profiling.
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    // 2. Take ownership of GPIO Ports and configure System Clock (84 MHz)
    let gpioa = dp.GPIOA.split(&mut dp.RCC);
    let gpiob = dp.GPIOB.split(&mut dp.RCC);
    let mut rcc = dp.RCC.constrain().freeze(Config::default().sysclk(84.MHz()));

    // 3. Initialize I2C1 and the MPU6050 Accelerometer
    let scl = gpiob.pb8.into_alternate_open_drain();
    let sda = gpiob.pb9.into_alternate_open_drain();
    let i2c = dp.I2C1.i2c(
        (scl, sda),
        stm32f4xx_hal::i2c::Mode::Fast {
            frequency: 400.kHz(),
            duty_cycle: stm32f4xx_hal::i2c::DutyCycle::Ratio2to1,
        },
        &mut rcc,
    );

    let mut delay = dp.TIM5.delay_us(&mut rcc);
    let mut mpu = mpu6050::Mpu6050::new(i2c);
    match mpu.init(&mut delay) {
        Ok(_) => hprintln!("MPU6050 Initialized Successfully!"),
        Err(_) => hprintln!("Failed to initialize MPU6050. Check wiring!"),
    }

    // 4. Initialize the TMC2209 Stepper Motor driver interface
    let step_pin = gpioa.pa8.into_push_pull_output();
    let dir_pin = gpioa.pa9.into_push_pull_output();
    let enable_pin = gpioa.pa10.into_push_pull_output();
    let mut motor = StepperMotor::new(step_pin, dir_pin, enable_pin);

    // 5. Initialize Hardware Timer 2 for the 50kHz DDA loop
    let mut timer = dp.TIM2.counter_hz(&mut rcc);
    timer.start(50.kHz()).unwrap();

    // 6. Initialize State Modules (Logger, High-Pass Filter, Ruckig Math)
    let mut logger = Logger::new();
    let mut hpf = VibrationFilter::new(0.95);
    
    let limits = KinematicLimits { v_max: 5.0, a_max: 10.0, j_max: 50.0 };
    let mut ruckig = Ruckig::new(limits);
    ruckig.current_state = KinematicState { p: 0.0, v: 0.0, a: 0.0 };

    // State machine variables
    let mut seq_state = 0;
    let mut idle_timer_ms = 0;
    let mut update_counter = 0;
    let mut global_time_ms = 0;

    let dt_step = 1.0 / 50000.0;
    let dt_ruckig = 0.001;

    hprintln!("--- DISSERTATION TEST: WCET DATA LOGGING ---");

    // THE SUPERLOOP
    loop {
        nb::block!(timer.wait()).unwrap();

        // --- SECTION A: THE PLANNER LOOP (1 kHz) ---
        update_counter += 1;
        if update_counter >= 50 {
            update_counter = 0; 

            if logger.is_logging {
                global_time_ms += 1;

                // --- THE SABOTAGE: ONLINE ADAPTATION ---
                if global_time_ms == 1000 && seq_state == 1 {
                    hprintln!("--- ONLINE ADAPTATION TRIGGERED! ---");
                    hprintln!("Injecting New Target: 0.0 Revolutions");
                    let mut target = KinematicState::default();
                    target.p = 0.0;
                    ruckig.calculate(target);
                }

                // Dump data after 3.5 seconds
                if global_time_ms > 3500 {
                    motor.disable();
                    logger.dump_and_reset();
                    idle_timer_ms = 0;
                    motor.enable(); 
                } else {
                    // Profile the WCET (Worst Case Execution Time)
                    let start_cycles = cortex_m::peripheral::DWT::cycle_count();
                    ruckig.update(dt_ruckig);
                    let end_cycles = cortex_m::peripheral::DWT::cycle_count();
                    let cycles_taken = end_cycles.wrapping_sub(start_cycles);

                    // Read physical vibration and pass through High-Pass Filter
                    let mut accel_y = 0.0;
                    if let Ok(acc) = mpu.get_acc() {
                        accel_y = hpf.process(acc.y);
                    }

                    logger.record(LogPoint {
                        time_ms: global_time_ms,
                        p_target: ruckig.current_state.p as f32,
                        v_target: ruckig.current_state.v as f32,
                        a_target: ruckig.current_state.a as f32,
                        accel_y,
                        cycles_taken,
                    });
                }
            } else {
                idle_timer_ms += 1;

                // Wait 4 seconds after finishing before starting the next one.
                if idle_timer_ms > 4000 {
                    let mut target = KinematicState::default();
                    if seq_state == 0 {
                        hprintln!("Generating Target: 20.0 Revolutions");
                        target.p = 20.0;
                        seq_state = 1;
                    } else {
                        hprintln!("Generating Target: 0.0 Revolutions");
                        target.p = 0.0;
                        seq_state = 0;
                    }

                    ruckig.calculate(target);
                    global_time_ms = 0;
                    logger.is_logging = true;
                }
            }
        }

        // --- SECTION B: THE MOTOR DRIVER LOOP (50 kHz) ---
        if logger.is_logging {
            motor.generate_pulses(ruckig.current_state.v as f64, dt_step);
        }
    }
}
