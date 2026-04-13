#![no_std]
#![no_main]

use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;
use defmt_rtt as _;
use panic_probe as _;
use stm32f4xx_hal::{pac, prelude::*, rcc::Config};

#[entry]
fn main() -> ! {
    let mut dp = pac::Peripherals::take().unwrap();

    // 1. Split GPIOA (requires access to PAC RCC)
    let gpioa = dp.GPIOA.split(&mut dp.RCC);
    let mut led = gpioa.pa8.into_push_pull_output();

    // 2. Configure system clocks
    let mut rcc = dp
        .RCC
        .constrain()
        .freeze(Config::default().sysclk(16.MHz()));

    // 3. Initialize TIM2
    // In this HAL version, counter_hz needs a mutable reference to the HAL RCC struct
    let mut timer = dp.TIM2.counter_hz(&mut rcc);
    timer.start(2.Hz()).unwrap();

    hprintln!("--- PROJECT 2: HARDWARE TIMERS ---");

    loop {
        hprintln!("Blink!");
        led.toggle();

        // Block until timer period expires
        nb::block!(timer.wait()).unwrap();
    }
}
