#![no_std]
#![no_main]

use cortex_m::peripheral::SYST;
use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;
use panic_halt as _;
use ruckig_rs::{KinematicLimits, KinematicState, Ruckig};

#[entry]
fn main() -> ! {
    let mut peripherals = cortex_m::Peripherals::take().unwrap();
    let syst = &mut peripherals.SYST;

    // Configure SysTick to be a simple cycle counter
    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
    syst.set_reload(0xFFFFFF); // Max value for 24-bit counter
    syst.clear_current();
    syst.enable_counter();

    hprintln!("Ruckig-rs Benchmark on Simulated Cortex-M4F (using SysTick)");

    // Helper to get elapsed cycles (SysTick is a down-counter)
    let get_cycles = || SYST::get_current();

    // Dataset of kinematic test cases: (start, target, limits)
    let cases = [
        ([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 2.0, 10.0]),
        ([0.0, 3.0, 0.0], [10.0, 0.0, 0.0], [5.0, 2.0, 10.0]),
        ([0.0, 10.0, 0.0], [5.0, 0.0, 0.0], [5.0, 2.0, 10.0]),
        ([0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [5.0, 2.0, 10.0]),
    ];

    let mut total_calc_cycles: u64 = 0;
    let mut max_calc_cycles: u32 = 0;
    let mut total_update_cycles: u64 = 0;
    let mut max_update_cycles: u32 = 0;

    for (_i, (start, target, lims)) in cases.iter().enumerate() {
        let limits = KinematicLimits {
            v_max: lims[0],
            a_max: lims[1],
            j_max: lims[2],
        };
        let mut otg = Ruckig::new(limits);
        otg.current_state = KinematicState {
            p: start[0],
            v: start[1],
            a: start[2],
        };
        let target_state = KinematicState {
            p: target[0],
            v: target[1],
            a: target[2],
        };

        let s1 = get_cycles();
        let success = otg.calculate(target_state);
        let e1 = get_cycles();

        let calc_cycles = if s1 >= e1 {
            s1 - e1
        } else {
            s1 + (0xFFFFFF - e1)
        };

        if success {
            total_calc_cycles += calc_cycles as u64;
            if calc_cycles > max_calc_cycles {
                max_calc_cycles = calc_cycles;
            }

            // Benchmark 100 update steps
            for _ in 0..100 {
                let s2 = get_cycles();
                let _ = otg.update(0.001);
                let e2 = get_cycles();
                let upd_cycles = if s2 >= e2 {
                    s2 - e2
                } else {
                    s2 + (0xFFFFFF - e2)
                };
                total_update_cycles += upd_cycles as u64;
                if upd_cycles > max_update_cycles {
                    max_update_cycles = upd_cycles;
                }
            }
        }
    }

    let avg_calc_cycles = total_calc_cycles / cases.len() as u64;
    let avg_update_cycles = total_update_cycles / (cases.len() * 100) as u64;

    hprintln!("--- Benchmark Results (Clock Cycles) ---");
    hprintln!("Trajectory Calculation (Mean): {}", avg_calc_cycles as u32);
    hprintln!("Trajectory Calculation (Max):  {}", max_calc_cycles);
    hprintln!(
        "Real-time update() Step (Mean): {}",
        avg_update_cycles as u32
    );
    hprintln!("Real-time update() Step (Max):  {}", max_update_cycles);

    let freq = 168.0;
    hprintln!("--- Benchmark Results (Microseconds @ 168MHz) ---");
    hprintln!(
        "Trajectory Calculation (Mean): {} us",
        (avg_calc_cycles as f64 / freq) as u32
    );
    hprintln!(
        "Trajectory Calculation (Max):  {} us",
        (max_calc_cycles as f64 / freq) as u32
    );
    hprintln!(
        "Real-time update() Step (Mean): {} us",
        (avg_update_cycles as f64 / freq) as u32
    );

    hprintln!("Benchmark Complete. Terminating...");
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);

    loop {}
}
