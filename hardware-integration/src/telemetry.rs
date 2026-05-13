use cortex_m_semihosting::hprintln;

#[derive(Default, Clone, Copy)]
pub struct LogPoint {
    pub time_ms: u32,
    pub p_target: f32,
    pub v_target: f32,
    pub a_target: f32,
    pub accel_y: f32,
    pub cycles_taken: u32,
}

pub const MAX_LOG_POINTS: usize = 4000;

pub struct Logger {
    buffer: [LogPoint; MAX_LOG_POINTS],
    pub index: usize,
    pub is_logging: bool,
}

impl Logger {
    pub fn new() -> Self {
        Self {
            buffer: [LogPoint::default(); MAX_LOG_POINTS],
            index: 0,
            is_logging: false,
        }
    }

    pub fn record(&mut self, point: LogPoint) {
        if self.index < MAX_LOG_POINTS {
            self.buffer[self.index] = point;
            self.index += 1;
        }
    }

    pub fn dump_and_reset(&mut self) {
        hprintln!("--- BEGIN CSV DATA ---");
        hprintln!("time_ms,p_target,v_target,a_target,accel_y,cycles_taken,time_us");
        for i in 0..self.index {
            let p = &self.buffer[i];
            // Convert raw CPU cycles to microseconds (84 cycles = 1us at 84MHz)
            let time_us = (p.cycles_taken as f32) / 84.0;
            hprintln!(
                "{},{},{},{},{},{},{}",
                p.time_ms, p.p_target, p.v_target, p.a_target, p.accel_y, p.cycles_taken, time_us
            );
        }
        hprintln!("--- END CSV DATA ---");
        
        self.index = 0;
        self.is_logging = false;
    }
}
