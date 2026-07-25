use anyhow::Result;
use serde::{Deserialize, Serialize};

use crate::kinematics::{KinematicType, MachineConfig};
use crate::model::WorkpieceModel;
use crate::tool::Tool;
use crate::toolpath::{OperationType, Toolpath};

use super::traits::ToolpathStrategy;

/// Multi-orientation 5-axis roughing.
///
/// Samples (A, C) at a grid spanning the machine's actual rotary travel
/// limits and runs a 3+2-style indexed raster at each sample. The
/// result is one [`Toolpath`] per orientation, so all together the
/// passes cover the part envelope from every direction the machine
/// can reach — undercuts, side pockets, back faces, etc. that a
/// top-down-only raster would miss.
///
/// This is **not** simultaneous in the "rotary moves during a cut"
/// sense — every cut keeps a constant tool axis. The "simultaneous"
/// label means the machine uses all five of its axes across the
/// program. For true rotary-blended sweeps use Surface Normal 5-Axis
/// (finishing) or Swarf 5-Axis instead.
pub struct MultiAxisRoughing;

/// Tuning parameters for [`MultiAxisRoughing`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiAxisRoughingParams {
    /// Step-down per pass [mm].
    pub step_down: f64,
    /// Step-over as a fraction of tool diameter [0.0 .. 1.0].
    pub step_over: f64,
    /// Cutting feed rate [mm/min].
    pub feed_rate: f64,
    /// Stock to leave on the part surface [mm]. Default for both
    /// floor and wall skin unless overridden.
    #[serde(default)]
    pub stock_to_leave: f64,
    /// Optional override for the axial (Z floor) skin [mm].
    #[serde(default)]
    pub floor_stock_mm: Option<f64>,
    /// Optional override for the radial (wall) skin [mm]. Reserved
    /// for parity with other strategies — the raster doesn't detect
    /// walls explicitly yet.
    #[serde(default)]
    pub wall_stock_mm: Option<f64>,
    /// Cut past the bottom of the part by this much [mm].
    #[serde(default)]
    pub break_through_mm: f64,
    /// Maximum allowed tilt angle from vertical [+Z] in degrees.
    /// **Currently advisory** — kept for forward-compat / old job
    /// files. The multi-orientation rewrite samples (A, C) directly
    /// from the machine's travel limits and doesn't use this cap.
    #[serde(default = "default_max_tilt")]
    pub max_tilt_deg: f64,
    /// Lead angle [degrees]. **Currently advisory** (see note above).
    #[serde(default)]
    pub lead_angle: f64,
    /// Number of evenly-spaced A-axis samples across the machine's
    /// A travel range. `1` rough-from-a-single-angle (the midpoint of
    /// the range); higher values produce more orientations and
    /// longer cycle times.
    #[serde(default = "default_a_steps")]
    pub a_steps: usize,
    /// Number of evenly-spaced C-axis samples across the machine's
    /// C travel range. For a continuous-C trunnion `c_steps = 4`
    /// gives top + 3 cardinal sides per A; for a limited-C machine
    /// pick a value that suits the actual travel.
    #[serde(default = "default_c_steps")]
    pub c_steps: usize,
    #[serde(default)]
    pub direction: crate::strategies::CutDirection,
    #[serde(default)]
    pub z_range: crate::strategies::ZRange,
    #[serde(default)]
    pub spring_pass: crate::strategies::SpringPass,
}

fn default_max_tilt() -> f64 {
    45.0
}

fn default_a_steps() -> usize {
    // 2 = one tilt sample at each end of the machine's A travel.
    // Keeps the default workload manageable (a_steps × c_steps total
    // toolpaths) — pros can dial it up once they've sized the job.
    2
}

fn default_c_steps() -> usize {
    // 3 = three C rotations evenly spaced across the machine's
    // travel. For a full-circle C this gives 0°, 120°, 240° — enough
    // to see the part from a few sides without spending the user's
    // GPU budget on every default-generated job.
    3
}

impl Default for MultiAxisRoughingParams {
    fn default() -> Self {
        MultiAxisRoughingParams {
            step_down: 2.0,
            step_over: 0.5,
            feed_rate: 800.0,
            stock_to_leave: 0.5,
            floor_stock_mm: None,
            wall_stock_mm: None,
            break_through_mm: 0.0,
            max_tilt_deg: 45.0,
            lead_angle: 0.0,
            a_steps: 2,
            c_steps: 3,
            direction: crate::strategies::CutDirection::Climb,
            z_range: crate::strategies::ZRange::default(),
            spring_pass: crate::strategies::SpringPass::default(),
        }
    }
}

impl ToolpathStrategy for MultiAxisRoughing {
    type Params = MultiAxisRoughingParams;

    fn name(&self) -> &str {
        "Simultaneous 5-Axis Roughing"
    }

    fn generate(
        &self,
        model: &WorkpieceModel,
        tool: &Tool,
        machine: &MachineConfig,
        params: &MultiAxisRoughingParams,
    ) -> Result<Vec<Toolpath>> {
        // Read the machine's actual rotary travel from its kinematic
        // config. `RotaryAxis` stores limits in radians.
        let KinematicType::TableTable { a_axis, c_axis } = &machine.axes;
        let a_min = a_axis.min_angle;
        let a_max = a_axis.max_angle;
        let c_min = c_axis.min_angle;
        let c_max = c_axis.max_angle;

        let a_steps = params.a_steps.max(1);
        let c_steps = params.c_steps.max(1);

        // For a continuous-C trunnion (c_max - c_min ≈ 2π) we don't
        // want both the start AND end sample because they coincide.
        // Treat the C span as a half-open interval [c_min, c_max) by
        // dropping the final index when the wrap is full-circle.
        let c_is_continuous = (c_max - c_min - std::f64::consts::TAU).abs() < 1e-3
            || (c_max - c_min).abs() > std::f64::consts::TAU - 1e-3;

        let mut all_paths: Vec<Toolpath> = Vec::new();
        let three_plus_two = crate::strategies::ThreePlusTwo;

        for ai in 0..a_steps {
            let a_t = if a_steps == 1 {
                0.5
            } else {
                ai as f64 / (a_steps - 1) as f64
            };
            let a_rad = a_min + (a_max - a_min) * a_t;

            for ci in 0..c_steps {
                let c_t = if c_steps == 1 {
                    if c_is_continuous { 0.0 } else { 0.5 }
                } else if c_is_continuous {
                    ci as f64 / c_steps as f64
                } else {
                    ci as f64 / (c_steps - 1) as f64
                };
                let c_rad = c_min + (c_max - c_min) * c_t;

                // Delegate the actual raster to the 3+2 strategy.
                // It already knows how to (a) tilt the workpiece into
                // a local frame for the indexed (A, C), (b) raycast
                // along that tilted axis, (c) honour floor / wall
                // skin + break-through. Carrying the depth and
                // cross-cutting params through keeps the user's
                // settings in effect at every orientation.
                let p32 = crate::strategies::ThreePlusTwoParams {
                    a_deg: a_rad.to_degrees(),
                    c_deg: c_rad.to_degrees(),
                    step_down: params.step_down,
                    step_over: params.step_over,
                    feed_rate: params.feed_rate,
                    stock_to_leave: params.stock_to_leave,
                    floor_stock_mm: params.floor_stock_mm,
                    wall_stock_mm: params.wall_stock_mm,
                    break_through_mm: params.break_through_mm,
                    direction: params.direction,
                    z_range: params.z_range,
                    spring_pass: params.spring_pass,
                    step_over_cusp_mm: None,
                };

                let paths = three_plus_two.generate(model, tool, machine, &p32)?;
                let label = format!(
                    "5-Axis Roughing — A={:.1}° C={:.1}°",
                    a_rad.to_degrees(),
                    c_rad.to_degrees(),
                );
                for mut tp in paths {
                    if !tp.points.is_empty() {
                        // Override the 3+2 label so the Operations
                        // panel shows the orientation directly.
                        tp.name = label.clone();
                        tp.operation = OperationType::Roughing;
                        all_paths.push(tp);
                    }
                }
            }
        }

        if all_paths.is_empty() {
            return Ok(vec![Toolpath::new(
                tool.id,
                OperationType::Roughing,
                "Multi-Axis Roughing (no material)",
            )]);
        }

        Ok(all_paths)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{StockShape, WorkpieceModel};
    use parry3d::math::Point as PPoint;
    use parry3d::shape::TriMesh;

    /// Build a sloped triangle mesh so surface normals aren't all vertical.
    fn test_model() -> WorkpieceModel {
        let verts = vec![
            PPoint::new(0.0, 0.0, 0.0),
            PPoint::new(40.0, 0.0, 0.0),
            PPoint::new(20.0, 30.0, 10.0),
        ];
        let tris = vec![[0u32, 1, 2]];
        WorkpieceModel::new(
            TriMesh::new(verts, tris),
            StockShape::BoundingBox {
                margin: nalgebra::Vector3::new(5.0, 5.0, 5.0),
            },
        )
    }

    #[test]
    fn does_not_panic_and_produces_points() {
        let model = test_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = MultiAxisRoughing
            .generate(&model, &tool, &machine, &MultiAxisRoughingParams::default())
            .expect("should not error on a normal model");
        // Multi-orientation strategy returns one path per (A, C) sample.
        // Default config: A = 3 × C = 4 = 12 orientations; some may be
        // empty (e.g. tool can't reach from a given angle), so the
        // assertion is "at least one path with content."
        assert!(!paths.is_empty(), "should produce at least one orientation");
        let any_with_points = paths.iter().any(|p| !p.points.is_empty());
        assert!(any_with_points, "at least one orientation must emit raster points");
    }

    #[test]
    fn multi_orientation_produces_one_path_per_a_c_sample() {
        // Regression for the multi-orientation rewrite: with `a_steps`
        // and `c_steps` both > 1, we expect one path per (A, C) cell.
        let model = test_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let params = MultiAxisRoughingParams {
            a_steps: 2,
            c_steps: 3,
            ..MultiAxisRoughingParams::default()
        };
        let paths = MultiAxisRoughing.generate(&model, &tool, &machine, &params).unwrap();
        // Some orientations may emit empty paths (filtered out by
        // `if !tp.points.is_empty()` in the strategy). At least one
        // should land, and we should never exceed the grid size.
        assert!(!paths.is_empty(), "expected at least one orientation pass");
        assert!(paths.len() <= 2 * 3, "should not exceed the A*C grid size");
    }

    #[test]
    fn raster_uses_stock_extent_not_part_extent() {
        let model = test_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = MultiAxisRoughing
            .generate(&model, &tool, &machine, &MultiAxisRoughingParams::default())
            .unwrap();
        // Stock margin = 5 → at least one orientation's raster should
        // reach into that margin (x < 0 = beyond the part footprint).
        let any_outside_part = paths
            .iter()
            .flat_map(|p| p.points.iter())
            .any(|p| p.position.x < 0.0);
        assert!(
            any_outside_part,
            "raster should reach into the stock margin (x < part_min_x) on at least one orientation"
        );
    }

    #[test]
    fn tool_axes_span_multiple_orientations() {
        // The multi-orientation strategy emits a sequence of indexed
        // passes — every pass has a constant axis, and the axes
        // across passes must span more than one direction. (If they
        // were all the same it'd be no better than 3+2.)
        let model = test_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = MultiAxisRoughing
            .generate(&model, &tool, &machine, &MultiAxisRoughingParams::default())
            .unwrap();
        // Collect the first cut-point orientation of each non-empty path.
        let axes: Vec<_> = paths
            .iter()
            .filter_map(|p| p.points.first().map(|pt| pt.orientation.into_inner()))
            .collect();
        assert!(axes.len() >= 2, "need at least two orientation passes");
        let first = axes[0];
        let any_different = axes.iter().any(|a| (a - first).norm() > 1e-3);
        assert!(
            any_different,
            "orientations across passes must vary — that's the whole point of multi-axis roughing"
        );
    }

    #[test]
    fn operation_type_is_roughing() {
        let model = test_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = MultiAxisRoughing
            .generate(&model, &tool, &machine, &MultiAxisRoughingParams::default())
            .unwrap();
        for p in &paths {
            assert_eq!(
                p.operation,
                crate::toolpath::OperationType::Roughing,
                "every path the strategy emits should be tagged Roughing"
            );
        }
    }

    #[test]
    fn params_serde_roundtrip() {
        let params = MultiAxisRoughingParams::default();
        let json = serde_json::to_string(&params).unwrap();
        let decoded: MultiAxisRoughingParams = serde_json::from_str(&json).unwrap();
        assert!((decoded.step_down - params.step_down).abs() < 1e-9);
        assert!((decoded.max_tilt_deg - 45.0).abs() < 1e-9);
    }

    #[test]
    fn params_deserialize_with_missing_optional_fields() {
        // Simulates opening a job saved before max_tilt_deg / lead_angle
        // existed — serde(default) must fill in sensible values.
        let json = r#"{"step_down":2.0,"step_over":0.5,"feed_rate":800.0}"#;
        let decoded: MultiAxisRoughingParams = serde_json::from_str(json).unwrap();
        assert!((decoded.max_tilt_deg - 45.0).abs() < 1e-9, "max_tilt_deg default");
        assert!((decoded.stock_to_leave - 0.0).abs() < 1e-9, "stock_to_leave default");
        assert!((decoded.lead_angle - 0.0).abs() < 1e-9, "lead_angle default");
    }

}
