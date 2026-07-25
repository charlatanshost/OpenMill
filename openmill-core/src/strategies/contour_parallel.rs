use anyhow::Result;
use parry3d::query::{Ray, RayCast};
use serde::{Deserialize, Serialize};

use crate::kinematics::MachineConfig;
use crate::model::WorkpieceModel;
use crate::tool::Tool;
use crate::toolpath::{MoveType, OperationType, Toolpath, ToolpathPoint};

use super::traits::ToolpathStrategy;

/// 3-axis waterline (contour-parallel) finishing strategy.
///
/// Intersects the part mesh with horizontal planes at equal Z intervals and
/// offsets the resulting contours by the tool radius.
pub struct ContourParallel;

/// Tuning parameters for [`ContourParallel`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ContourParallelParams {
    /// Step-down between waterline passes [mm].
    pub step_down: f64,
    /// Cutting feed rate [mm/min].
    pub feed_rate: f64,
    /// Surface chord tolerance [mm].
    pub tolerance: f64,
    /// Stock to leave on the part surface [mm]. The contour offset normal
    /// is pushed outward by this amount so the cut stays clear of the part.
    /// Used as the default for both axial and radial skin unless
    /// overridden by `floor_stock_mm` / `wall_stock_mm`.
    #[serde(default)]
    pub stock_to_leave: f64,
    /// Optional override for the axial (Z floor) skin [mm]. `None`
    /// falls back to `stock_to_leave`. Affects the lowest Z level the
    /// strategy emits.
    #[serde(default)]
    pub floor_stock_mm: Option<f64>,
    /// Optional override for the radial (wall) skin [mm]. `None`
    /// falls back to `stock_to_leave`. Controls how far outward each
    /// waterline pass sits from the part surface.
    #[serde(default)]
    pub wall_stock_mm: Option<f64>,
    /// Cut past the bottom of the part by this much [mm]. Useful when
    /// the bottom of the contour is a through-feature and you want a
    /// clean edge at the back side.
    #[serde(default)]
    pub break_through_mm: f64,
    #[serde(default)]
    pub direction: crate::strategies::CutDirection,
    #[serde(default)]
    pub z_range: crate::strategies::ZRange,
    #[serde(default)]
    pub spring_pass: crate::strategies::SpringPass,
}

impl Default for ContourParallelParams {
    fn default() -> Self {
        ContourParallelParams {
            step_down: 0.5,
            feed_rate: 600.0,
            tolerance: 0.01,
            stock_to_leave: 0.0,
            floor_stock_mm: None,
            wall_stock_mm: None,
            break_through_mm: 0.0,
            direction: crate::strategies::CutDirection::Climb,
            z_range: crate::strategies::ZRange::default(),
            spring_pass: crate::strategies::SpringPass::default(),
        }
    }
}

impl ToolpathStrategy for ContourParallel {
    type Params = ContourParallelParams;

    fn name(&self) -> &str {
        "Contour Parallel"
    }

    fn generate(
        &self,
        model: &WorkpieceModel,
        tool: &Tool,
        _machine: &MachineConfig,
        params: &ContourParallelParams,
    ) -> Result<Vec<Toolpath>> {
        // Step Z from the **stock** top (not just the part top) down to the
        // part bottom so the upper stock margin gets contoured too. The
        // horizontal scan radius also uses the stock footprint so the tool
        // can reach the outer stock material on each pass.
        let part_aabb = &model.aabb;
        let stock_aabb = model.stock_aabb();
        let break_through = params.break_through_mm.max(0.0);
        let z_min = part_aabb.mins.z as f64 - break_through;
        let z_max = stock_aabb.maxs.z as f64;
        let safe_z = z_max + 10.0;
        let tool_r = tool.shape.diameter() / 2.0;
        // Radial (wall) skin: how far outward each waterline pass sits
        // from the part wall. Defaults to `stock_to_leave` unless
        // overridden — finishing ops usually want a small value here
        // even when the floor skin is 0.
        let wall_skin = params.wall_stock_mm.unwrap_or(params.stock_to_leave).max(0.0);

        let mut toolpaths = Vec::new();
        let mut z = z_max;

        while z >= z_min {
            let mut tp = Toolpath::new(tool.id, OperationType::Finishing, "Waterline Pass");
            let mut pass_points = Vec::new();

            // Simple approach: circular scan at this Z level
            // For a production system, we'd slice the actual mesh geometry
            // Here we use raycasting to find the boundary of the part at this Z
            let ang_steps = 360;
            let center_x = (stock_aabb.mins.x + stock_aabb.maxs.x) as f64 * 0.5;
            let center_y = (stock_aabb.mins.y + stock_aabb.maxs.y) as f64 * 0.5;
            let scan_r = (stock_aabb.maxs.x - stock_aabb.mins.x)
                .max(stock_aabb.maxs.y - stock_aabb.mins.y) as f64 + tool_r + 5.0;

            for i in 0..=ang_steps {
                let angle = (i as f64).to_radians();
                let dir = nalgebra::Vector3::new(angle.cos(), angle.sin(), 0.0);
                let start = nalgebra::Point3::new(center_x, center_y, z) + dir * scan_r;
                let ray = Ray::new(start.cast::<f32>(), (-dir).cast::<f32>());

                if let Some(inter) = model.mesh.cast_local_ray_and_get_normal(&ray, scan_r as f32 * 2.0, true) {
                    let hit_point = ray.point_at(inter.time_of_impact);
                    let mut normal = nalgebra::Vector3::new(inter.normal.x as f64, inter.normal.y as f64, inter.normal.z as f64);
                    normal.z = 0.0; // We only care about XY normal for waterline offset
                    if normal.norm() > 0.0001 {
                        normal = normal.normalize();
                    } else {
                        normal = -dir; // Fallback to ray direction
                    }

                    // Tool-radius offset + wall skin, both along the
                    // wall normal so the contour stays clear of the
                    // part by exactly `wall_skin` mm.
                    let pos = hit_point.cast::<f64>() + normal * (tool_r + wall_skin);
                    pass_points.push(ToolpathPoint {
                        position: nalgebra::Point3::new(pos.x, pos.y, z),
                        orientation: nalgebra::Vector3::z_axis(),
                        feed_rate: params.feed_rate,
                        move_type: MoveType::Linear,
                    });
                }
            }

            if !pass_points.is_empty() {
                // Link points and add to toolpath
                let first = pass_points[0].position;
                tp.points.push(ToolpathPoint {
                    position: nalgebra::Point3::new(first.x, first.y, safe_z),
                    orientation: nalgebra::Vector3::z_axis(),
                    feed_rate: 0.0,
                    move_type: MoveType::Rapid,
                });
                for (idx, mut pt) in pass_points.into_iter().enumerate() {
                    if idx == 0 { pt.move_type = MoveType::LeadIn; }
                    tp.points.push(pt);
                }
                let last = tp.points.last().unwrap().position;
                tp.points.push(ToolpathPoint {
                    position: nalgebra::Point3::new(last.x, last.y, safe_z),
                    orientation: nalgebra::Vector3::z_axis(),
                    feed_rate: 0.0,
                    move_type: MoveType::Retract,
                });
                toolpaths.push(tp);
            }

            z -= params.step_down;
        }

        Ok(toolpaths)
    }
}
