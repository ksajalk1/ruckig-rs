#![no_std]
#![no_main]

// cortex_m_rt provides the startup code and the #[entry] attribute
// to define the entry point of our bare-metal application.
use cortex_m_rt::entry;
// cortex_m_semihosting allows us to send debug text over the SWD debugger connection back to the host PC.
use cortex_m_semihosting::hprintln;
// defmt_rtt is a logging framework. We aren't actively using it,
// but panic_probe depends on it being linked to handle crash reports.
use defmt_rtt as _;
// panic_probe defines what the microcontroller should do if the Rust code panics.
// It catches the panic and prints the backtrace over the debugger.
use panic_probe as _;

// Import the Hardware Abstraction Layer (HAL) for the STM32F4xx family.
// pac: Peripheral Access Crate (raw registers)
// prelude: Common traits needed for HAL methods
// rcc::Config: Used to configure the clock tree
use stm32f4xx_hal::{pac, prelude::*, rcc::Config};

// Import our custom online trajectory generator library
use ruckig_rs::{KinematicLimits, KinematicState, Ruckig};

// A structure to store telemetry data in RAM.
// We use `[derive(Default, Clone, Copy)]` so we can easily create a large array of them.
#[derive(Default, Clone, Copy)]
struct LogPoint {
    time_ms: u32,
    p_target: f32,
    v_target: f32,
    a_target: f32,
    cycles_taken: u32,
}

    // We allocate space for 4000 points.
// this allows us to capture exactly 4.0 seconds of continuous trajectory data
const MAX_LOG_POINTS: usize = 4000;

// The #[entry] macro tells the linker that this function is the start of our program.
// It returns `!` (the never type) because embedded programs should never exit.
#[entry]
fn main() -> ! {
    // 1. Take ownership of the Device Peripherals (STM32 hardware registers)
    // and Core Peripherals (ARM Cortex-M specific registers).
    // The `.unwrap()` guarantees we only ever take them once.
    let mut dp = pac::Peripherals::take().unwrap();
    let mut cp = cortex_m::Peripherals::take().unwrap();

    // 2. Enable the DWT (Data Watchpoint and Trace) Cycle Counter.
    // This is an internal hardware stopwatch in the ARM core.
    // We use it to precisely measure the Worst-Case Execution Time (WCET) of our math.
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    // 3. Take ownership of GPIO Port A.
    // The `split()` method breaks the single port block into individual, safe pin structs.
    let gpioa = dp.GPIOA.split(&mut dp.RCC);

    // 4. Configure the System Clock.
    // We take the RCC (Reset and Clock Control) block, configure it for 84 MHz,
    // and "freeze" it so it cannot be accidentally changed later.
    // 84 MHz is chosen to ensure fast floating-point math execution.
    let mut rcc = dp
        .RCC
        .constrain()
        .freeze(Config::default().sysclk(84.MHz()));

    // 5. Configure the 3 output pins needed to talk to the TMC2209 Stepper Driver.
    // into_push_pull_output() ensures these pins can actively drive 3.3V (HIGH) or 0V (LOW).
    let mut step_pin = gpioa.pa8.into_push_pull_output();
    let mut dir_pin = gpioa.pa9.into_push_pull_output();
    let mut enable_pin = gpioa.pa10.into_push_pull_output();

    // The TMC2209 requires the Enable (EN) pin to be pulled LOW to turn the motor ON.
    enable_pin.set_low();
    // Set an initial direction (HIGH = Clockwise, LOW = Counter-Clockwise).
    dir_pin.set_high();

    // 6. Initialize Hardware Timer 2 (TIM2).
    // This timer is the heart of our control loop. We configure it to tick
    // 50,000 times per second (50 kHz).
    // This means our inner loop will run exactly once every 20 microseconds.
    let mut timer = dp.TIM2.counter_hz(&mut rcc);
    timer.start(50.kHz()).unwrap();

    hprintln!("--- DISSERTATION TEST: WCET DATA LOGGING ---");

    // Initialize Ruckig Planner with kinematic limits
    let limits = KinematicLimits {
        v_max: 5.0,  // Max speed: 5 rev/s (fast!)
        a_max: 10.0, // Max acceleration: 10 rev/s^2
        j_max: 50.0, // Max jerk: 50 rev/s^3
    };
    let mut ruckig = Ruckig::new(limits);
    
    // Set the initial physical state of the motor (stopped at position 0).
    ruckig.current_state = KinematicState {
        p: 0.0,
        v: 0.0,
        a: 0.0,
    };

    // State machine variables to control when we calculate new targets.
    let mut seq_state = 0;
    let mut idle_timer_ms = 0;

    // Variables for the Digital Differential Analyzer (DDA) stepper generation.
    let mut phase: f64 = 0.0;
    let mut update_counter = 0;
    let steps_per_unit = 1600.0; // 1/8th microstepping = 200 steps * 8 = 1600 pulses per rev.

    // Time constants
    let dt_step = 1.0 / 50000.0; // The duration of one DDA loop (20 microseconds)
    let dt_ruckig = 0.001;       // The duration between Ruckig updates (1 millisecond)

    // Allocate space to buffer the telemetry data.
    let mut log_buffer = [LogPoint::default(); MAX_LOG_POINTS];
    let mut log_index = 0;
    let mut is_logging = false;
    let mut global_time_ms = 0;

    // THE SUPERLOOP
    loop {
        nb::block!(timer.wait()).unwrap();

        // --- SECTION A: THE PLANNER LOOP (1 kHz) ---
        update_counter += 1;
        if update_counter >= 50 {
            update_counter = 0; 

            if is_logging {
                global_time_ms += 1;

                // --- THE SABOTAGE: ONLINE ADAPTATION ---
                // Exactly 1.0 second into the forward move, we violently change the target
                // back to 0.0 to force an overshoot-recovery braking profile.
                if global_time_ms == 1000 && seq_state == 1 {
                    hprintln!("--- ONLINE ADAPTATION TRIGGERED! ---");
                    hprintln!("Injecting New Target: 0.0 Revolutions");
                    let mut target = KinematicState::default();
                    target.p = 0.0;
                    ruckig.calculate(target);
                }

                // Stop logging and dump data after exactly 3.5 seconds.
                if global_time_ms > 3500 {
                    is_logging = false;

                    // Turn off the motor driver (pull HIGH) so the motor doesn't get hot while printing.
                    enable_pin.set_high();

                    // Dump all the collected RAM data over the serial connection.
                    hprintln!("--- BEGIN CSV DATA ---");
                    hprintln!("time_ms,p_target,v_target,a_target,cycles_taken,time_us");
                    // Iterate through the RAM buffer and print the stored telemetry
                    for i in 0..log_index {
                        let point = &log_buffer[i];
                        // Convert raw CPU cycles to microseconds (84 cycles = 1us at 84MHz)
                        let time_us = (point.cycles_taken as f32) / 84.0;
                        hprintln!(
                            "{},{},{},{},{},{}",
                            point.time_ms,
                            point.p_target,
                            point.v_target,
                            point.a_target,
                            point.cycles_taken,
                            time_us
                        );
                    }
                    hprintln!("--- END CSV DATA ---");
                    
                    // Reset variables to prepare for the next trajectory
                    log_index = 0;
                    idle_timer_ms = 0;
                    // Turn the motor driver back on (holding torque)
                    enable_pin.set_low(); 
                } else {
                    // Profile the WCET (Worst Case Execution Time) of the Ruckig algorithm.
                    
                    // 1. Snapshot the CPU cycle counter before math starts.
                    let start_cycles = cortex_m::peripheral::DWT::cycle_count();
                    
                    // 2. Evaluate the instantaneous trajectory state for this millisecond.
                    ruckig.update(dt_ruckig);
                    
                    // 3. Snapshot the CPU cycle counter after math finishes.
                    let end_cycles = cortex_m::peripheral::DWT::cycle_count();
                    
                    // 4. Calculate delta. (wrapping_sub safely handles the counter resetting to 0).
                    let cycles_taken = end_cycles.wrapping_sub(start_cycles);

                    // Save the calculated state and execution time into our RAM buffer.
                    if log_index < MAX_LOG_POINTS {
                        log_buffer[log_index] = LogPoint {
                            time_ms: global_time_ms,
                            p_target: ruckig.current_state.p as f32,
                            v_target: ruckig.current_state.v as f32,
                            a_target: ruckig.current_state.a as f32,
                            cycles_taken,
                        };
                        log_index += 1;
                    }
                }
            } else {
                // If we are not logging, we are in an idle state waiting to trigger the next move.
                idle_timer_ms += 1;

                // Wait 4 seconds (4000 ms) after the previous move finishes before starting the next one.
                if idle_timer_ms > 4000 {
                    let mut target = KinematicState::default();
                    
                    // Toggle the target between Position 20.0 and Position 0.0
                    if seq_state == 0 {
                        hprintln!("Generating Target: 20.0 Revolutions");
                        target.p = 20.0;
                        seq_state = 1;
                    } else {
                        hprintln!("Generating Target: 0.0 Revolutions");
                        target.p = 0.0;
                        seq_state = 0;
                    }

                    // Calculate the 7-phase trajectory boundaries (Offline Planning).
                    // Note: This does NOT physically move the motor. It just builds the math plan.
                    ruckig.calculate(target);
                    
                    global_time_ms = 0;
                    is_logging = true; // This will trigger the DDA loop to start moving the motor.
                }
            }
        }

        // --- SECTION B: THE MOTOR DRIVER LOOP (50 kHz) ---
        // This code executes extremely fast (every 20 microseconds).
        // It uses a Digital Differential Analyzer (DDA) to translate a floating-point
        // velocity into perfectly timed, discrete digital pulses.
        
        // Only output physical pulses if we are actively executing a trajectory.
        if is_logging {
            // Get the current mathematical velocity required for this millisecond.
            let v_target = ruckig.current_state.v;
            
            // Calculate how many pulses we need to fire in one second to achieve this velocity.
            let f_step = libm::fabs(v_target) * steps_per_unit;

            // Accumulate fractional microsteps based on how much time has passed (20us).
            phase += f_step * dt_step;

            // When our fractional accumulator exceeds 1.0, it's time to fire a real physical pulse.
            if phase >= 1.0 {
                // Subtract 1.0 to keep the fractional remainder (prevents drifting errors over time).
                phase -= 1.0;

                // Set the physical DIR pin based on whether our velocity is positive or negative.
                if v_target >= 0.0 {
                    dir_pin.set_high();
                } else {
                    dir_pin.set_low();
                }

                // Fire the STEP pulse. 
                // The TMC2209 driver requires the STEP pin to go HIGH, wait a tiny bit, and go LOW.
                step_pin.set_high();
                // Delay for ~2.3 microseconds to ensure the driver registers the electrical spike.
                cortex_m::asm::delay(200); 
                step_pin.set_low();
            }
        }
    }
}