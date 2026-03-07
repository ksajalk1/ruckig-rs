use ruckig_rs::{KinematicLimits, KinematicState, Ruckig};

#[test]
fn test_online_target_interruption() {
    // 1. Setup: Constraints are V=2, A=2, J=10
    let limits = KinematicLimits {
        v_max: 2.0,
        a_max: 2.0,
        j_max: 10.0,
    };
    let mut ruckig = Ruckig::new(limits);

    // 2. Start moving to Position 10.0
    let target_a = KinematicState {
        p: 10.0,
        v: 0.0,
        a: 0.0,
    };
    assert!(ruckig.calculate(target_a));

    // 3. Run for 1.0 second (mid-motion)
    let dt = 0.01;
    let mut time = 0.0;
    while time < 1.0 {
        ruckig.update(dt);
        time += dt;
    }

    // Capture state at interruption
    let state_at_interrupt = ruckig.current_state;
    // Note: In no_std tests, println might not show unless --nocapture is used
    // but we can assert on the values.

    // Verify we are actually moving
    assert!(
        state_at_interrupt.v > 0.1,
        "Should be moving before interrupt"
    );

    // 4. NEW COMMAND: Suddenly change target to -5.0 (Reversal)
    let target_b = KinematicState {
        p: -5.0,
        v: 0.0,
        a: 0.0,
    };
    let success = ruckig.calculate(target_b);
    assert!(success, "Online calculation failed");

    // 5. Verify Continuity: The new trajectory must start exactly where we left off
    // In our implementation, calculate sets time_elapsed to 0.0
    let new_start_state = ruckig.active_profile.unwrap().integrate(0.0);

    assert!(
        (new_start_state.p - state_at_interrupt.p).abs() < 1e-6,
        "Position discontinuity! Expected {}, got {}",
        state_at_interrupt.p,
        new_start_state.p
    );
    assert!(
        (new_start_state.v - state_at_interrupt.v).abs() < 1e-6,
        "Velocity discontinuity! Expected {}, got {}",
        state_at_interrupt.v,
        new_start_state.v
    );
    assert!(
        (new_start_state.a - state_at_interrupt.a).abs() < 1e-6,
        "Acceleration discontinuity! Expected {}, got {}",
        state_at_interrupt.a,
        new_start_state.a
    );

    // 6. Finish the move to the new target
    let mut timeout = 0;
    while ruckig.active_profile.is_some() && timeout < 5000 {
        ruckig.update(dt);
        timeout += 1;
    }
    assert!(timeout < 5000, "Trajectory timed out");

    // 7. Validate we reached Target B (-5.0), not Target A (10.0)
    assert!(
        (ruckig.current_state.p - (-5.0)).abs() < 1e-4,
        "Final position wrong: {}",
        ruckig.current_state.p
    );
    assert!(
        (ruckig.current_state.v).abs() < 1e-4,
        "Final velocity wrong: {}",
        ruckig.current_state.v
    );
}
