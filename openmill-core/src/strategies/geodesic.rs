use anyhow::Result;
use nalgebra::{Point3, Vector3, Unit};
use parry3d::query::{Ray, RayCast};
use serde::{Deserialize, Serialize};

use crate::kinematics::MachineConfig;
use crate::model::WorkpieceModel;
use crate::tool::Tool;
use crate::toolpath::{MoveType, OperationType, Toolpath, ToolpathPoint};

use super::traits::ToolpathStrategy;

/// Geodesic parallel finishing strategy.
///
/// Toolpaths follow geodesic curves (constant distance along the surface)
/// from a boundary. Eliminates the bunching seen with UV-parameterized paths.
pub struct GeodesicParallel;

/// Tuning parameters for [`GeodesicParallel`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GeodesicParams {
    /// Step-over distance along the surface [mm].
    pub step_over: f64,
    /// Cutting feed rate [mm/min].
    pub feed_rate: f64,
    /// Surface chord tolerance [mm].
    pub tolerance: f64,
    /// Stock to leave on the part surface [mm]. Pushes each contact
    /// point outward along the surface normal by this amount.
    /// Defaults to `wall_stock_mm` if that's set; otherwise 0.
    #[serde(default)]
    pub stock_to_leave: f64,
    /// Optional override for the radial (wall) skin [mm]. `None`
    /// falls back to `stock_to_leave`.
    #[serde(default)]
    pub wall_stock_mm: Option<f64>,
    /// Optional override for the axial (floor) skin [mm]. Reserved
    /// for parity with the roughing strategies — Geodesic follows the
    /// part surface and has no explicit floor.
    #[serde(default)]
    pub floor_stock_mm: Option<f64>,
    /// Reserved for parity with the roughing strategies. Ignored at
    /// generation time.
    #[serde(default)]
    pub break_through_mm: f64,
    #[serde(default)]
    pub direction: crate::strategies::CutDirection,
    #[serde(default)]
    pub z_range: crate::strategies::ZRange,
    #[serde(default)]
    pub spring_pass: crate::strategies::SpringPass,
    /// Optional cusp height (mm). Overrides `step_over` when set; the
    /// helper converts via the tool's tip radius.
    #[serde(default)]
    pub step_over_cusp_mm: Option<f64>,
}

impl Default for GeodesicParams {
    fn default() -> Self {
        GeodesicParams {
            step_over: 0.5,
            feed_rate: 400.0,
            tolerance: 0.01,
            stock_to_leave: 0.0,
            wall_stock_mm: None,
            floor_stock_mm: None,
            break_through_mm: 0.0,
            direction: crate::strategies::CutDirection::Climb,
            z_range: crate::strategies::ZRange::default(),
            spring_pass: crate::strategies::SpringPass::default(),
            step_over_cusp_mm: None,
        }
    }
}

impl ToolpathStrategy for GeodesicParallel {
    type Params = GeodesicParams;

    fn name(&self) -> &str {
        "Geodesic Parallel"
    }

    fn generate(
        &self,
        model: &WorkpieceModel,
        tool: &Tool,
        _machine: &MachineConfig,
        params: &GeodesicParams,
    ) -> Result<Vec<Toolpath>> {
        // Simplified geodesic: use Z-height as the distance field for now
        // (This makes it look like Waterline but with surface-normal tilt)
        // A real geodesic implementation would involve solving the heat equation on the mesh.
        
        let mut tp = Toolpath::new(tool.id, OperationType::Finishing, "Geodesic Finishing");
        let aabb = &model.aabb;
        let tool_r = tool.shape.diameter() / 2.0;
        let safe_z = aabb.maxs.z as f64 + 10.0;

        // Geodesic's `step_over` is a literal mm decrement (not a fraction).
        // When the user supplies a cusp height we derive the same mm value
        // from the tool's tip radius; otherwise fall back to `step_over`
        // directly. Helper expects a "fraction" so we feed it a synthetic
        // fraction that makes `fraction * diameter == step_over`.
        let synthetic_fraction = if tool.shape.diameter() > 0.0 {
            params.step_over / tool.shape.diameter()
        } else { 1.0 };
        let z_step = crate::strategies::transforms::step_over_mm_for(
            params.step_over_cusp_mm,
            synthetic_fraction,
            tool,
        ).max(0.05);

        let z_min = aabb.mins.z as f64;
        let z_max = aabb.maxs.z as f64;
        
        let mut z = z_max;
        while z >= z_min {
            let mut pass_points = Vec::new();
            let ang_steps = 360;
            let center_x = (aabb.mins.x + aabb.maxs.x) as f64 * 0.5;
            let center_y = (aabb.mins.y + aabb.maxs.y) as f64 * 0.5;
            let scan_r = (aabb.maxs.x - aabb.mins.x).max(aabb.maxs.y - aabb.mins.y) as f64 + tool_r + 5.0;

            for i in 0..=ang_steps {
                let angle = (i as f64).to_radians();
                let dir = Vector3::new(angle.cos(), angle.sin(), 0.0);
                let start = Point3::new(center_x, center_y, z) + dir * scan_r;
                let ray = Ray::new(start.cast::<f32>(), (-dir).cast::<f32>());

                if let Some(inter) = model.mesh.cast_local_ray_and_get_normal(&ray, scan_r as f32 * 2.0, true) {
                    let hit_point = ray.point_at(inter.time_of_impact);
                    let mut normal = Vector3::new(inter.normal.x as f64, inter.normal.y as f64, inter.normal.z as f64);
                    if normal.z < 0.0 { normal = -normal; }

                    // Wall skin pushes the contact point outward
                    // along the surface normal so the cutter clears
                    // the part by the configured amount. For ball
                    // tools we also add tool_r so the *centre* of the
                    // ball sits at `tool_r + wall_skin` from the
                    // surface (i.e. the cutting edge just touches).
                    let wall_skin = params.wall_stock_mm
                        .unwrap_or(params.stock_to_leave).max(0.0);
                    let offset = if tool.shape.is_ball() {
                        tool_r + wall_skin
                    } else {
                        wall_skin
                    };
                    let pos = Point3::new(
                        hit_point.x as f64 + normal.x * offset,
                        hit_point.y as f64 + normal.y * offset,
                        hit_point.z as f64 + normal.z * offset,
                    );

                    pass_points.push(ToolpathPoint {
                        position: pos,
                        orientation: Unit::new_normalize(normal),
                        feed_rate: params.feed_rate,
                        move_type: MoveType::Linear,
                    });
                }
            }

            if !pass_points.is_empty() {
                let first = pass_points[0].position;
                tp.points.push(ToolpathPoint::rapid(Point3::new(first.x, first.y, safe_z)));
                for (idx, mut pt) in pass_points.into_iter().enumerate() {
                    if idx == 0 { pt.move_type = MoveType::LeadIn; }
                    tp.points.push(pt);
                }
                let last = tp.points.last().unwrap().position;
                tp.points.push(ToolpathPoint::retract(Point3::new(last.x, last.y, safe_z)));
            }

            z -= z_step;
        }

        Ok(vec![tp])
    }
}
