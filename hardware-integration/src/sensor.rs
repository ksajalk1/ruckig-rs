pub struct VibrationFilter {
    alpha: f32,
    prev_raw: f32,
    prev_filtered: f32,
}

impl VibrationFilter {
    pub fn new(alpha: f32) -> Self {
        Self {
            alpha,
            prev_raw: 0.0,
            prev_filtered: 0.0,
        }
    }

    /// Process a new raw reading through the first-order recursive High-Pass Filter (HPF).
    /// This removes gravity/static offset, allowing high-frequency vibrations to pass.
    pub fn process(&mut self, current_raw: f32) -> f32 {
        let filtered = self.alpha * (self.prev_filtered + current_raw - self.prev_raw);
        self.prev_raw = current_raw;
        self.prev_filtered = filtered;
        filtered
    }
}
