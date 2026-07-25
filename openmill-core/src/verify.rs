//! Toolpath verification.
//!
//! Pre-export sanity checks against a job. Each check is conservative: a
//! `Warning` flags something probably-OK but worth a look; an `Error` means
//! the post-processor would emit G-code that crashes the machine or behaves
//! undefined.
//!
//! Catches the most common ways to lose a tool:
//! - point outside the machine's linear travel limits, measured in the
//!   **machine frame** — the pivot-compensated position the post emits, not
//!   the workpiece coordinate, which on a trunnion diverges from it sharply
//!   as A grows
//! - tool axis reachable only with an out-of-range A or C joint
//! - a `MoveType::Linear` (cutting) point with `feed_rate <= 0`
//! - tool-tip path dives **below** the part's bottom (Z < part bottom)
//! - holder collision against the part mesh at a sampled pose
//!
//! The verifier is read-only — it never modifies the job — so the UI can
//! safely call it before every export and surface results in the log.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

use crate::kinematics::{JointSolver, MachineConfig, TableTable};
use crate::model::WorkpieceModel;
use crate::tool::{holder_collision, Tool};
use crate::toolpath::{MoveType, Toolpath};

/// Severity of a verification finding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IssueLevel {
    Warning,
    Error,
}

/// A single verification finding.
#[derive(Debug, Clone)]
pub struct Issue {
    pub level: IssueLevel,
    /// Free-form human-readable description.
    pub message: String,
    /// Index of the toolpath in the input slice that triggered the issue,
    /// or `None` for job-wide issues.
    pub toolpath_idx: Option<usize>,
    /// Index of the offending point within that toolpath, when relevant.
    pub point_idx: Option<usize>,
}

impl Issue {
    fn err(msg: impl Into<String>) -> Self {
        Self { level: IssueLevel::Error,   message: msg.into(), toolpath_idx: None, point_idx: None }
    }
    fn warn(msg: impl Into<String>) -> Self {
        Self { level: IssueLevel::Warning, message: msg.into(), toolpath_idx: None, point_idx: None }
    }
    fn at(mut self, tp: usize, pt: usize) -> Self {
        self.toolpath_idx = Some(tp);
        self.point_idx = Some(pt);
        self
    }
}

/// Run every available check and return the combined issue list.
///
/// `model` may be `None` — the gouge / holder checks then skip.
pub fn verify_job(
    toolpaths: &[Toolpath],
    machine: &MachineConfig,
    tools: &[Tool],
    model: Option<&WorkpieceModel>,
) -> Vec<Issue> {
    let mut issues = Vec::new();
    if toolpaths.is_empty() {
        issues.push(Issue::warn("No toolpaths to verify."));
        return issues;
    }

    // IK is built once; failure here disables the rotary-limit check rather
    // than aborting the whole verification.
    let tt = TableTable::new(machine.clone()).ok();

    for (tp_idx, tp) in toolpaths.iter().enumerate() {
        check_axis_limits(tp, tp_idx, machine, tt.as_ref(), &mut issues);
        check_feed_rates(tp, tp_idx, &mut issues);
        if let Some(m) = model {
            check_below_part(tp, tp_idx, m, &mut issues);
            check_holder_collisions(tp, tp_idx, tools, m, &mut issues);
        }
    }

    issues
}

/// Most issues of one kind to report per toolpath before collapsing the rest
/// into a single summary line — a wholly unreachable path would otherwise
/// push one issue per point into the UI log.
const MAX_ISSUES_PER_KIND: usize = 5;

/// Check that every point is reachable and lands inside the linear travel.
///
/// Two things this deliberately does *not* do:
///
/// * It does not re-test A and C against their limits after IK. `ik` filters
///   by those limits itself and reports [`IkError::OutOfLimits`] when nothing
///   survives, so a post-IK re-check can only ever be dead code — the reason
///   an earlier version of this function silently passed out-of-limits
///   orientations straight through to the post.
/// * It does not compare the workpiece coordinate against travel. The axes
///   have to reach the *machine-frame* position, which the rotary swing and
///   pivot offset can move a long way from the programmed point.
///
/// [`IkError::OutOfLimits`]: crate::kinematics::IkError::OutOfLimits
fn check_axis_limits(
    tp: &Toolpath,
    tp_idx: usize,
    machine: &MachineConfig,
    tt: Option<&TableTable>,
    issues: &mut Vec<Issue>,
) {
    let lim = &machine.travel_limits;

    // Kinematics failed to build — fall back to checking the programmed
    // coordinate, which is better than checking nothing.
    let Some(tt) = tt else {
        for (i, p) in tp.points.iter().enumerate() {
            for (name, v, (lo, hi)) in [
                ("X", p.position.x, lim.x),
                ("Y", p.position.y, lim.y),
                ("Z", p.position.z, lim.z),
            ] {
                if v < lo || v > hi {
                    issues.push(Issue::err(format!(
                        "{name}={v:.3} outside travel [{lo:.1}, {hi:.1}] in \"{}\" point #{i}",
                        tp.name,
                    )).at(tp_idx, i));
                }
            }
        }
        return;
    };

    // One solver per toolpath: the machine is free to reposition between
    // toolpaths, but has to stay continuous within one.
    let mut solver = JointSolver::new(tt);
    let mut unreachable = 0usize;
    let mut over_travel = 0usize;

    for (i, p) in tp.points.iter().enumerate() {
        let joints = match solver.solve_point(tt, p) {
            Ok(j) => j,
            Err(e) => {
                unreachable += 1;
                if unreachable <= MAX_ISSUES_PER_KIND {
                    issues.push(Issue::err(format!(
                        "Tool axis ({:.3}, {:.3}, {:.3}) is unreachable in \"{}\" point #{i}: {e}",
                        p.orientation.x, p.orientation.y, p.orientation.z, tp.name,
                    )).at(tp_idx, i));
                }
                continue;
            }
        };

        let [mx, my, mz, a, c] = joints;
        for (name, v, (lo, hi)) in [("X", mx, lim.x), ("Y", my, lim.y), ("Z", mz, lim.z)] {
            if v < lo || v > hi {
                over_travel += 1;
                if over_travel <= MAX_ISSUES_PER_KIND {
                    issues.push(Issue::err(format!(
                        "Machine {name}={v:.3} outside travel [{lo:.1}, {hi:.1}] in \
                         \"{}\" point #{i} (workpiece {:.3}, {:.3}, {:.3} at A{a:.2}° C{c:.2}°)",
                        tp.name, p.position.x, p.position.y, p.position.z,
                    )).at(tp_idx, i));
                }
            }
        }
    }

    if unreachable > MAX_ISSUES_PER_KIND {
        issues.push(Issue::err(format!(
            "…and {} more unreachable points in \"{}\"",
            unreachable - MAX_ISSUES_PER_KIND, tp.name,
        )));
    }
    if over_travel > MAX_ISSUES_PER_KIND {
        issues.push(Issue::err(format!(
            "…and {} more over-travel points in \"{}\"",
            over_travel - MAX_ISSUES_PER_KIND, tp.name,
        )));
    }
}

fn check_feed_rates(tp: &Toolpath, tp_idx: usize, issues: &mut Vec<Issue>) {
    for (i, p) in tp.points.iter().enumerate() {
        let needs_feed = matches!(p.move_type, MoveType::Linear | MoveType::LeadIn | MoveType::LeadOut);
        if needs_feed && p.feed_rate <= 0.0 {
            issues.push(Issue::err(format!(
                "Cutting move with feed = 0 in \"{}\" point #{}",
                tp.name, i,
            )).at(tp_idx, i));
        }
        if needs_feed && p.feed_rate > 100_000.0 {
            issues.push(Issue::warn(format!(
                "Implausibly high feed = {:.0} mm/min in \"{}\" point #{}",
                p.feed_rate, tp.name, i,
            )).at(tp_idx, i));
        }
    }
}

fn check_below_part(tp: &Toolpath, tp_idx: usize, model: &WorkpieceModel, issues: &mut Vec<Issue>) {
    // Only a coarse test: if a *cutting* point drops below the model AABB's
    // bottom, the tool is plunging through the part. Doesn't catch
    // tool-radius gouging on walls — that's a much heavier swept-volume
    // analysis we can add later.
    let z_floor = model.aabb.mins.z as f64;
    for (i, p) in tp.points.iter().enumerate() {
        if matches!(p.move_type, MoveType::Linear | MoveType::LeadIn) {
            // 0.05 mm fudge so floating-point matches don't trip the check.
            if p.position.z < z_floor - 0.05 {
                issues.push(Issue::warn(format!(
                    "Cut at Z={:.3} is below part floor Z={:.3} in \"{}\" point #{}",
                    p.position.z, z_floor, tp.name, i,
                )).at(tp_idx, i));
                // One per toolpath is enough — don't spam the log.
                break;
            }
        }
    }
}

fn check_holder_collisions(
    tp: &Toolpath,
    tp_idx: usize,
    tools: &[Tool],
    model: &WorkpieceModel,
    issues: &mut Vec<Issue>,
) {
    let Some(tool) = tools.iter().find(|t| t.id == tp.tool_id) else { return };
    if tool.holder.is_none() { return; }
    // Sample every Nth point so we don't pay O(verts × points) — the holder
    // typically swept-collides over many adjacent points so a stride still
    // catches it.
    let stride = (tp.points.len() / 64).max(1);
    let mut reported = 0usize;
    for (i, p) in tp.points.iter().enumerate().step_by(stride) {
        let translation = Translation3::new(p.position.x as f32, p.position.y as f32, p.position.z as f32);
        let rotation = UnitQuaternion::rotation_between(
            &Vector3::z(),
            &Vector3::new(p.orientation.x as f32, p.orientation.y as f32, p.orientation.z as f32),
        ).unwrap_or(UnitQuaternion::identity());
        let pose: Isometry3<f32> = Isometry3::from_parts(translation.into(), rotation);
        if holder_collision(tool, &pose, &model.mesh).is_some() {
            issues.push(Issue::err(format!(
                "Tool holder hits the part at \"{}\" point #{}",
                tp.name, i,
            )).at(tp_idx, i));
            reported += 1;
            if reported >= 5 { break; } // limit log spam
        }
    }
}

/// Quick bool helper: any errors in the issue list?
pub fn has_errors(issues: &[Issue]) -> bool {
    issues.iter().any(|i| i.level == IssueLevel::Error)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::default_machines::default_trunnion_config;
    use parry3d::shape::TriMesh;
    use crate::strategies::{ThreePlusTwo, ThreePlusTwoParams, ToolpathStrategy};
    use crate::tool::Tool;
    use crate::model::{StockShape, WorkpieceModel};
    use parry3d::math::Point as PPoint;

    fn unit_cube_model() -> WorkpieceModel {
        let v = vec![
            PPoint::<f32>::new(-10.0, -10.0, 0.0), PPoint::<f32>::new(10.0, -10.0, 0.0),
            PPoint::<f32>::new(10.0,  10.0, 0.0), PPoint::<f32>::new(-10.0,  10.0, 0.0),
            PPoint::<f32>::new(-10.0, -10.0, 5.0), PPoint::<f32>::new(10.0, -10.0, 5.0),
            PPoint::<f32>::new(10.0,  10.0, 5.0), PPoint::<f32>::new(-10.0,  10.0, 5.0),
        ];
        let t = vec![
            [0u32, 1, 2], [0, 2, 3],
            [4, 6, 5],    [4, 7, 6],
            [0, 1, 5],    [0, 5, 4],
            [1, 2, 6],    [1, 6, 5],
            [2, 3, 7],    [2, 7, 6],
            [3, 0, 4],    [3, 4, 7],
        ];
        WorkpieceModel::new(
            TriMesh::new(v, t),
            StockShape::BoundingBox { margin: nalgebra::Vector3::new(2.0, 2.0, 2.0) },
        )
    }

    #[test]
    fn flags_zero_feed_on_a_cutting_move() {
        let mut tp = Toolpath::new(1, crate::OperationType::Roughing, "bad");
        tp.points.push(crate::ToolpathPoint::rapid(nalgebra::Point3::new(0.0, 0.0, 5.0)));
        tp.points.push(crate::ToolpathPoint {
            position: nalgebra::Point3::new(10.0, 0.0, 5.0),
            orientation: Vector3::z_axis(),
            feed_rate: 0.0, // ← bad
            move_type: MoveType::Linear,
        });
        let issues = verify_job(&[tp], &default_trunnion_config(), &[], None);
        assert!(issues.iter().any(|i| i.level == IssueLevel::Error && i.message.contains("feed = 0")));
    }

    #[test]
    fn flags_x_outside_travel_limits() {
        let mut tp = Toolpath::new(1, crate::OperationType::Roughing, "out");
        tp.points.push(crate::ToolpathPoint::rapid(nalgebra::Point3::new(99999.0, 0.0, 5.0)));
        let issues = verify_job(&[tp], &default_trunnion_config(), &[], None);
        assert!(issues.iter().any(|i| i.level == IssueLevel::Error && i.message.contains("X=")));
    }

    /// Regression: an orientation no rotary pair can reach used to slip
    /// through verification entirely. `ik` filters by rotary limits and
    /// returns `Err(OutOfLimits)`, and the old `if let Ok(..)` swallowed
    /// exactly the case the check existed to catch — after which the post
    /// substituted A=0, C=0 and cut the part flat.
    #[test]
    fn flags_orientation_outside_rotary_limits() {
        use crate::kinematics::{KinematicType, RotaryAxis};

        let mut machine = default_trunnion_config();
        // A restricted to [0°, 10°] — a 60° tilt is unreachable on either
        // branch (the secondary one is negative A).
        machine.axes = KinematicType::TableTable {
            a_axis: RotaryAxis {
                axis_vector: Vector3::x_axis(),
                min_angle: 0.0,
                max_angle: 10_f64.to_radians(),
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
        let mut tp = Toolpath::new(1, crate::OperationType::Roughing, "unreachable");
        tp.points.push(crate::ToolpathPoint {
            position: nalgebra::Point3::new(0.0, 0.0, 0.0),
            orientation: nalgebra::Unit::new_normalize(Vector3::new(tilt.sin(), 0.0, tilt.cos())),
            feed_rate: 500.0,
            move_type: MoveType::Linear,
        });

        let issues = verify_job(&[tp], &machine, &[], None);
        assert!(
            issues.iter().any(|i| i.level == IssueLevel::Error && i.message.contains("unreachable")),
            "out-of-limits orientation must be an error, got: {issues:#?}"
        );
    }

    /// Regression: travel was compared against the *workpiece* coordinate.
    /// With the table tilted, the machine-frame position the post emits can
    /// be far outside travel while the programmed point looks harmless.
    #[test]
    fn flags_over_travel_only_visible_in_machine_frame() {
        let mut machine = default_trunnion_config();
        machine.travel_limits = crate::AxisLimits {
            x: (-200.0, 200.0),
            y: (-200.0, 200.0),
            z: (-200.0, 200.0),
        };

        // Workpiece point sits comfortably inside every limit…
        let pos = nalgebra::Point3::new(0.0, 0.0, 160.0);
        let lim = &machine.travel_limits;
        assert!(pos.x > lim.x.0 && pos.x < lim.x.1);
        assert!(pos.y > lim.y.0 && pos.y < lim.y.1);
        assert!(pos.z > lim.z.0 && pos.z < lim.z.1);

        // …but at A = 90° the trunnion swings it about the pivot 50 mm below
        // the table, putting machine Y at −210 mm — 10 mm past the stop.
        let a = 90_f64.to_radians();
        let mut tp = Toolpath::new(1, crate::OperationType::Roughing, "swung");
        tp.points.push(crate::ToolpathPoint {
            position: pos,
            orientation: nalgebra::Unit::new_normalize(Vector3::new(0.0, a.sin(), a.cos())),
            feed_rate: 500.0,
            move_type: MoveType::Linear,
        });

        let issues = verify_job(&[tp], &machine, &[], None);
        assert!(
            issues.iter().any(|i| i.level == IssueLevel::Error && i.message.contains("Machine Y=")),
            "machine-frame over-travel must be flagged, got: {issues:#?}"
        );
    }

    #[test]
    fn clean_3plus2_toolpath_has_no_errors() {
        let model = unit_cube_model();
        let tool = Tool::flat_end(1, "6mm", 6.0, 20.0);
        // The default trunnion's Z travel is [-150, 0] (spindle nose at Z=0,
        // table descends). Our test toolpath lives in workpiece coords with
        // positive Z above the part — widen the limits so the limit check
        // measures what we actually care about: no other error categories.
        let mut machine = default_trunnion_config();
        machine.travel_limits = crate::AxisLimits {
            x: (-500.0, 500.0),
            y: (-500.0, 500.0),
            z: (-500.0, 500.0),
        };
        let params = ThreePlusTwoParams::default();
        let paths = ThreePlusTwo.generate(&model, &tool, &machine, &params).unwrap();
        let issues = verify_job(&paths, &machine, std::slice::from_ref(&tool), Some(&model));
        // Allow warnings (cuts can dip below the part floor as the cleared
        // pocket nears stock_min.z), but no errors should fire.
        assert!(
            !has_errors(&issues),
            "clean toolpath should have no errors, got: {:#?}",
            issues.iter().filter(|i| i.level == IssueLevel::Error).collect::<Vec<_>>(),
        );
    }
}
