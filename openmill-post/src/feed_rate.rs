//! Inverse-time (G93) feed calculation.
//!
//! Joint resolution itself lives in [`openmill_core::JointSolver`] — every
//! post-processor drives one solver per toolpath so that the A/C words it
//! emits stay continuous, and so that an unreachable orientation aborts the
//! export instead of quietly becoming a flat move.

use anyhow::Result;
use openmill_core::{JointSolver, MachineConfig, TableTable, ToolpathPoint};

/// Default maximum rotary axis velocity [deg/min] — typical hobby servo.
pub const MAX_ROTARY_VELOCITY: f64 = 3600.0;

/// Compute the G93 inverse-time F-word value for a move between two 5-axis
/// toolpath points.
///
/// Returns `F = 1.0 / time_in_minutes`, where `time_in_minutes` is the
/// estimated move duration based on the slowest of:
///
/// - **Linear travel:** machine-frame XYZ distance ÷ programmed feed rate.
/// - **A-axis rotation:** |ΔA| ÷ [`MAX_ROTARY_VELOCITY`].
/// - **C-axis rotation:** |ΔC| ÷ [`MAX_ROTARY_VELOCITY`].
///
/// Near the A ≈ 0° singularity a small orientation change can produce a huge
/// ΔC.  Dividing by [`MAX_ROTARY_VELOCITY`] naturally clamps the C velocity
/// and slows the move to a safe speed.
///
/// # Errors
///
/// Fails when either point is unreachable on this machine.  Posts that
/// already hold solved joints should call
/// [`inverse_time_feed_from_joints`] instead — passing the joints they are
/// actually emitting keeps ΔC consistent with the commanded C, which matters
/// once C has been unwound past ±180°.
pub fn compute_inverse_time_feed(
    from: &ToolpathPoint,
    to: &ToolpathPoint,
    machine: &MachineConfig,
) -> Result<f64> {
    let tt = TableTable::new(machine.clone())?;
    let mut solver = JointSolver::new(&tt);
    let sf = solver.solve_point(&tt, from)?;
    let st = solver.solve_point(&tt, to)?;
    Ok(inverse_time_feed_from_joints(&sf, &st, to.feed_rate))
}

/// Context line attached when a point cannot be posted.
///
/// Posting stops here by design.  There is no safe way to write a block for a
/// move the machine cannot make: emitting the workpiece coordinate with the
/// rotaries flat produces a *plausible* line whose geometry is wrong by the
/// whole commanded tilt, and a G-code file that looks complete is far more
/// dangerous than an export that fails with a point number.
pub(crate) fn unreachable_msg(toolpath: &str, point_idx: usize) -> String {
    format!(
        "cannot post \"{toolpath}\" point #{point_idx}: no machine position reaches this \
         tool tip and axis — retilt the toolpath or widen the rotary limits"
    )
}

/// Inverse-time F word for a move between two already-solved joint vectors
/// `[X mm, Y mm, Z mm, A deg, C deg]`.
pub fn inverse_time_feed_from_joints(from: &[f64; 5], to: &[f64; 5], feed_mm_min: f64) -> f64 {
    let feed = feed_mm_min.max(1.0);

    // Machine-frame linear distance.
    let dx = to[0] - from[0];
    let dy = to[1] - from[1];
    let dz = to[2] - from[2];
    let machine_dist = (dx * dx + dy * dy + dz * dz).sqrt();
    let linear_time = machine_dist / feed;

    // Rotary-axis displacement (degrees).
    let delta_a = (to[3] - from[3]).abs();
    let delta_c = (to[4] - from[4]).abs();

    // Clamp rotary velocities to MAX_ROTARY_VELOCITY.
    // Near A≈0° singularity, delta_c can be huge for small orientation
    // changes — dividing by MAX_ROTARY_VELOCITY naturally yields a long
    // time / small F, which slows the move to a safe speed.
    let a_time = delta_a / MAX_ROTARY_VELOCITY;
    let c_time = delta_c / MAX_ROTARY_VELOCITY;

    let total_time = linear_time.max(a_time).max(c_time).max(1e-9);
    1.0 / total_time
}

// ── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use nalgebra::{Point3, Unit, Vector3};
    use openmill_core::{KinematicType, MoveType, RotaryAxis};

    fn default_machine() -> MachineConfig {
        openmill_core::kinematics::default_trunnion_config()
    }

    #[test]
    fn g93_linear_no_rotation() {
        // 10 mm linear move at F1000 mm/min, no rotation.
        // time = 10/1000 = 0.01 min → F = 100.
        let from = ToolpathPoint {
            position: Point3::new(0.0, 0.0, 0.0),
            orientation: Vector3::z_axis(),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        };
        let to = ToolpathPoint {
            position: Point3::new(10.0, 0.0, 0.0),
            orientation: Vector3::z_axis(),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        };

        let f = compute_inverse_time_feed(&from, &to, &default_machine()).unwrap();
        assert_abs_diff_eq!(f, 100.0, epsilon = 1e-6);
    }

    #[test]
    fn near_singularity_clamps_feed() {
        // Two points with tool axis ~1° from vertical but different C angles.
        // IK gives ΔC ≈ 90°, clamped by MAX_ROTARY_VELOCITY → slow F.
        let a_rad = 1.0_f64.to_radians();
        let from = ToolpathPoint {
            position: Point3::new(0.0, 0.0, 0.0),
            orientation: Unit::new_normalize(Vector3::new(
                a_rad.sin(),
                0.0,
                a_rad.cos(),
            )),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        };
        let to = ToolpathPoint {
            position: Point3::new(1.0, 0.0, 0.0),
            orientation: Unit::new_normalize(Vector3::new(
                0.0,
                a_rad.sin(),
                a_rad.cos(),
            )),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        };

        let f = compute_inverse_time_feed(&from, &to, &default_machine()).unwrap();

        // Without rotary clamping, pure-linear F ≈ 1000 (1 mm at 1000 mm/min).
        // With 90° C rotation at 3600 deg/min max, F ≈ 40.
        assert!(f < 100.0, "near-singularity should clamp F, got {f}");
        assert!(f > 1.0, "F should remain positive, got {f}");
    }

    /// An unreachable orientation is an error, not a silently-flattened move.
    #[test]
    fn unreachable_orientation_is_an_error() {
        let mut machine = default_machine();
        machine.axes = KinematicType::TableTable {
            a_axis: RotaryAxis {
                axis_vector: Vector3::x_axis(),
                min_angle: 0.0,
                max_angle: 5_f64.to_radians(),
                home_angle: 0.0,
            },
            c_axis: RotaryAxis {
                axis_vector: Vector3::z_axis(),
                min_angle: (-360_f64).to_radians(),
                max_angle: (360_f64).to_radians(),
                home_angle: 0.0,
            },
        };
        let tilt = 60_f64.to_radians();
        let pt = ToolpathPoint {
            position: Point3::origin(),
            orientation: Unit::new_normalize(Vector3::new(tilt.sin(), 0.0, tilt.cos())),
            feed_rate: 500.0,
            move_type: MoveType::Linear,
        };

        assert!(compute_inverse_time_feed(&pt, &pt, &machine).is_err());
    }

    /// The F word is derived from the joints actually emitted, so an unwound
    /// C (say 190°) is timed as the 10° move it is, not a 350° rewind.
    #[test]
    fn feed_uses_commanded_c_not_wrapped_c() {
        let from = [0.0, 0.0, 0.0, 30.0, 180.0];
        let unwound = [0.0, 0.0, 0.0, 30.0, 190.0];
        let wrapped = [0.0, 0.0, 0.0, 30.0, -170.0];

        let f_unwound = inverse_time_feed_from_joints(&from, &unwound, 1000.0);
        let f_wrapped = inverse_time_feed_from_joints(&from, &wrapped, 1000.0);

        // Larger F = faster move. The 10° step must be far quicker than the
        // 350° one.
        assert!(
            f_unwound > f_wrapped * 30.0,
            "unwound C should time as a short move: {f_unwound} vs {f_wrapped}"
        );
    }
}
