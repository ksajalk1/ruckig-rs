use ruckig_rs::{KinematicLimits, KinematicState, Ruckig};

#[test]
fn test_cpp_compatibility_single_dof_basic() {
    let limits = KinematicLimits {
        v_max: 1.0,
        a_max: 1.0,
        j_max: 1.0,
    };
    let mut ruckig = Ruckig::new(limits);

    ruckig.current_state = KinematicState {
        p: 0.0,
        v: 0.0,
        a: 0.0,
    };
    let target = KinematicState {
        p: 1.0,
        v: 0.0,
        a: 0.0,
    };

    assert!(ruckig.calculate(target));

    // C++ test expected ~3.1748 seconds
    let duration = ruckig.active_profile.unwrap().duration();
    assert!((duration - 3.1748).abs() < 1e-3);
}

#[test]
fn test_cpp_compatibility_zero_move() {
    let limits = KinematicLimits {
        v_max: 1.0,
        a_max: 1.0,
        j_max: 1.0,
    };
    let mut ruckig = Ruckig::new(limits);

    ruckig.current_state = KinematicState {
        p: 1.0,
        v: -2.0,
        a: 3.0,
    };
    let target = KinematicState {
        p: 1.0,
        v: -2.0,
        a: 3.0,
    };

    // Calculate should return true but duration 0
    assert!(ruckig.calculate(target));
    let duration = ruckig.active_profile.unwrap().duration();
    assert!(duration < 1e-12);
}

#[test]
fn test_cpp_compatibility_overshoot() {
    let limits = KinematicLimits {
        v_max: 800.0,
        a_max: 40000.0,
        j_max: 200000.0,
    };
    let mut ruckig = Ruckig::new(limits);

    // Initial velocity 1200 exceeds v_max 800
    ruckig.current_state = KinematicState {
        p: 1300.0,
        v: 1200.0,
        a: 0.0,
    };
    let target = KinematicState {
        p: 1400.0,
        v: 0.0,
        a: 0.0,
    };

    // Note: Our current implementation doesn't fully implement the braking integration yet
    // but the calculator should still try to find a valid profile if possible.
    // In C++, the duration for this specific case was 0.167347
    assert!(ruckig.calculate(target));
    let duration = ruckig.active_profile.unwrap().duration();
    assert!((duration - 0.167347).abs() < 1e-4);
}

#[test]
fn test_cpp_compatibility_accel_limited_3dof_first_dof() {
    let limits = KinematicLimits {
        v_max: 1.0,
        a_max: 1.0,
        j_max: 1.0,
    };
    let mut ruckig = Ruckig::new(limits);

    ruckig.current_state = KinematicState {
        p: 0.0,
        v: 0.0,
        a: 0.0,
    };
    let target = KinematicState {
        p: 1.0,
        v: 0.0,
        a: 0.0,
    };

    // This is same as basic but testing independent min duration logic
    assert!(ruckig.calculate(target));
    let duration = ruckig.active_profile.unwrap().duration();
    assert!((duration - 3.1748021039).abs() < 1e-7);
}
