use anyhow::Result;
use nalgebra::{Point3, Unit, Vector3};
use parry3d::query::{PointQuery, Ray, RayCast};
use serde::{Deserialize, Serialize};

use crate::kinematics::MachineConfig;
use crate::model::WorkpieceModel;
use crate::tool::Tool;
use crate::toolpath::{MoveType, OperationType, Toolpath, ToolpathPoint};

use super::traits::ToolpathStrategy;

/// Simultaneous 4-axis strategy.
///
/// X, Y, Z, and A all move continuously during cutting. The A-axis rotates
/// the part while the tool traces an axial profile, producing wrapping
/// toolpaths around a rotary workpiece. Typical applications: cylindrical
/// roughing/finishing, camshaft lobes, turbine blade roots.
///
/// The strategy sweeps A from `a_start_deg` through `a_start_deg + a_sweep_deg`
/// in angular step-over increments. At each A angle the tool is positioned
/// radially to the stock surface (raycast inward), producing a continuous
/// helical or ring-wound path.
pub struct Simultaneous4Axis;

/// Tuning parameters for [`Simultaneous4Axis`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Simultaneous4AxisParams {
    /// Axial step-over (slicing thickness) [mm].
    #[serde(default = "default_step_down")]
    pub step_over_axial: f64,

    /// Angular resolution for surface sampling [degrees].
    #[serde(default = "default_a_step_over")]
    pub angular_resolution_deg: f64,

    /// Cutting feed rate [mm/min].
    #[serde(default = "default_feed_rate")]
    pub feed_rate: f64,

    /// Stock to leave on the part surface [mm].
    #[serde(default)]
    pub stock_to_leave: f64,

    /// Tool path pattern.
    #[serde(default)]
    pub pattern: crate::strategies::DrivePattern,

    /// Tolerance for surface sampling [mm].
    #[serde(default = "default_tolerance")]
    pub tolerance: f64,

    #[serde(default)]
    pub direction: crate::strategies::CutDirection,
    #[serde(default)]
    pub z_range: crate::strategies::ZRange,
    #[serde(default)]
    pub spring_pass: crate::strategies::SpringPass,
}

fn default_a_step_over() -> f64 { 2.0 }
fn default_step_down() -> f64 { 0.5 }
fn default_feed_rate() -> f64 { 800.0 }
fn default_tolerance() -> f64 { 0.01 }

impl Default for Simultaneous4AxisParams {
    fn default() -> Self {
        Simultaneous4AxisParams {
            step_over_axial: 0.5,
            angular_resolution_deg: 2.0,
            feed_rate: 800.0,
            stock_to_leave: 0.0,
            pattern: crate::strategies::DrivePattern::Parallel,
            tolerance: 0.01,
            direction: crate::strategies::CutDirection::Climb,
            z_range: crate::strategies::ZRange::default(),
            spring_pass: crate::strategies::SpringPass::default(),
        }
    }
}

impl ToolpathStrategy for Simultaneous4Axis {
    type Params = Simultaneous4AxisParams;

    fn name(&self) -> &str {
        "Simultaneous 4-Axis"
    }

    fn generate(
        &self,
        model: &WorkpieceModel,
        tool: &Tool,
        _machine: &MachineConfig,
        params: &Simultaneous4AxisParams,
    ) -> Result<Vec<Toolpath>> {
        let stock = model.stock_aabb();
        let tool_r = tool.shape.diameter() / 2.0;

        // Rotary axis is X. Center is YZ stock midpoint.
        let cy = (stock.mins.y + stock.maxs.y) as f64 * 0.5;
        let cz = (stock.mins.z + stock.maxs.z) as f64 * 0.5;
        
        let x_min = stock.mins.x as f64;
        let x_max = stock.maxs.x as f64;
        let r_max = ((stock.maxs.y as f64 - cy).powi(2) + (stock.maxs.z as f64 - cz).powi(2)).sqrt() + 10.0;

        let mut all_points = Vec::new();

        let x_step = params.step_over_axial.max(0.01);
        let a_step = params.angular_resolution_deg.to_radians().max(0.1_f64.to_radians());

        // Tool body envelope check uses a capsule of radius `tool_r`
        // along the flute length. For flat/ball/bull tools this matches
        // the actual envelope; for chamfer/tapered mills it's a
        // conservative bound (the cone fits inside the capsule), which
        // prevents the flute body from gouging beyond the sphere we
        // used to check.
        let flute_len = tool.shape.flute_length().max(tool_r);
        let body_step = (tool_r * 0.7).max(0.5);
        let body_samples = ((flute_len / body_step).ceil() as usize).max(3);

        let mut x = x_min;
        while x <= x_max {
            let mut current_pass: Vec<ToolpathPoint> = Vec::new();
            let mut theta = 0.0;

            // Helper: push the in-flight contiguous arc into `all_points`
            // when we hit a gap (missing hit, far-side hit, or no clear
            // orientation). Without this break a `Linear` would link two
            // non-adjacent θ values straight through whatever feature
            // the radial ray missed.
            macro_rules! flush_pass {
                () => {
                    if !current_pass.is_empty() {
                        all_points.push(std::mem::take(&mut current_pass));
                    }
                };
            }

            while theta < std::f64::consts::TAU {
                // 1. Find surface point at this theta.
                // In our kinematics, Rx(A) * [0,0,1] = [0, sin A, cos A].
                // So theta=0 is top (Z+), theta=90 is front (Y+).
                let sin_t = theta.sin();
                let cos_t = theta.cos();
                let ray_origin = Point3::new(x as f32, (cy + r_max * sin_t) as f32, (cz + r_max * cos_t) as f32);
                let ray_dir = Vector3::new(0.0, -sin_t as f32, -cos_t as f32);
                let ray = Ray::new(ray_origin, ray_dir);

                let hit = model.mesh.cast_local_ray_and_get_normal(&ray, (r_max * 2.0) as f32, true);
                let Some(hit) = hit else {
                    flush_pass!();
                    theta += a_step;
                    continue;
                };

                let p_surface = ray.point_at(hit.time_of_impact);
                let p_f64 = Point3::new(p_surface.x as f64, p_surface.y as f64, p_surface.z as f64);
                let mut n = Vector3::new(hit.normal.x as f64, hit.normal.y as f64, hit.normal.z as f64);

                // Radial direction from the rotary axis to the contact
                // point. For open-ended meshes the ray can traverse the
                // part and hit the far side — when that happens
                // `theta_dir` and `p_dir` point opposite ways, the
                // dot-product flip misclassifies `n`, and `ball_center`
                // ends up inside the part.
                let dy = p_f64.y - cy;
                let dz = p_f64.z - cz;
                let p_radial = (dy * dy + dz * dz).sqrt();
                if p_radial < 1e-6 {
                    flush_pass!();
                    theta += a_step;
                    continue;
                }
                let p_dir = Vector3::new(0.0, dy / p_radial, dz / p_radial);
                let theta_dir = Vector3::new(0.0, sin_t, cos_t);
                if p_dir.dot(&theta_dir) < 0.0 {
                    flush_pass!();
                    theta += a_step;
                    continue;
                }
                if n.dot(&p_dir) < 0.0 { n = -n; }

                let r_total = tool_r + params.stock_to_leave;
                let ball_center = p_f64 + n * r_total;

                // 2. Find a collision-free orientation. Search alpha
                //    around theta in ±5° steps up to ±90°, validating
                //    the tool BODY (a capsule of radius `tool_r` along
                //    the flute length) against the mesh.
                let mut best_alpha = None;
                let target_alpha = theta;

                'alpha_search: for offset_deg in (0..=90).step_by(5) {
                    for sign in [0.0, -1.0, 1.0] {
                        if offset_deg == 0 && sign != 0.0 { continue; }
                        if offset_deg != 0 && sign == 0.0 { continue; }

                        let alpha = target_alpha + sign * (offset_deg as f64).to_radians();
                        let v = Vector3::new(0.0, alpha.sin(), alpha.cos());

                        // Reject any alpha where `v` points away from
                        // the surface — the cutter would face into the
                        // part on the wrong side.
                        if v.dot(&n) <= 0.0 { continue; }

                        // Candidate tool tip + body-clearance check.
                        // Walk up the flute and require each sampled
                        // axis point to be at least `cutter_radius(h)`
                        // away from the mesh. Using the *per-height*
                        // radius keeps tapered / chamfer mills from
                        // being falsely rejected — at the tip a
                        // chamfer mill's effective radius is just
                        // `tip_diameter/2`, not `tool_r`.
                        //
                        // The sphere region near the tip is excluded
                        // from the body check (start_h = tool_r) so
                        // the cutting contact itself doesn't get
                        // flagged.
                        let pos_candidate = ball_center - v * tool_r;
                        let mut clear = true;
                        let start_h = tool_r;
                        let span = (flute_len - start_h).max(0.0);
                        for k in 0..=body_samples {
                            let h = start_h + (k as f64 / body_samples as f64) * span;
                            let r_at_h = tool.shape.cutter_radius_at(h);
                            let axis_pt = parry3d::math::Point::new(
                                (pos_candidate.x + v.x * h) as f32,
                                (pos_candidate.y + v.y * h) as f32,
                                (pos_candidate.z + v.z * h) as f32,
                            );
                            let proj = model.mesh.project_local_point(&axis_pt, false);
                            let d = (proj.point - axis_pt).norm() as f64;
                            if d < r_at_h - 0.05 {
                                clear = false;
                                break;
                            }
                        }

                        if clear {
                            best_alpha = Some(alpha);
                            break 'alpha_search;
                        }
                    }
                }

                let Some(alpha) = best_alpha else {
                    // No safe orientation at this theta — flush the
                    // in-flight arc and skip. The toolpath retracts
                    // and restarts on the next safe theta rather than
                    // slicing through whatever feature blocked the
                    // cutter.
                    flush_pass!();
                    theta += a_step;
                    continue;
                };

                let v = Vector3::new(0.0, alpha.sin(), alpha.cos());
                // Emit the spherical-envelope tip for every tool
                // shape: position the tip so the cutter sphere of
                // radius `tool_r` centred at `ball_center` doesn't
                // gouge regardless of v vs n misalignment. Matches
                // what the body check above validated.
                let pos = ball_center - v * tool_r;

                // Two safety checks on the link from the previous
                // emitted point to this one:
                //   (a) Geometric step cap. On a smooth surface the
                //       chord between adjacent θ samples is tiny
                //       (sub-millimetre at typical angular steps). A
                //       jump > 2 × tool_r means the surface stepped
                //       laterally by more than a tool diameter — the
                //       cutter shouldn't sweep that far in one feed.
                //   (b) Trajectory raycast. Even a small step can
                //       still slice a thin feature (e.g. a Benchy
                //       exhaust-stack wall). Cast a ray from the
                //       previous point toward the new one; if it
                //       crosses the mesh, the link would gouge.
                // Either failure flushes the pass so the toolpath
                // retracts and rapids over the discontinuity.
                if let Some(last) = current_pass.last() {
                    let delta = pos - last.position;
                    let dist = delta.norm();
                    let mut break_here = dist > 2.0 * tool_r;
                    if !break_here && dist > 1e-3 {
                        let dir = delta / dist;
                        let traj_ray = Ray::new(
                            parry3d::math::Point::new(
                                last.position.x as f32,
                                last.position.y as f32,
                                last.position.z as f32,
                            ),
                            Vector3::new(dir.x as f32, dir.y as f32, dir.z as f32),
                        );
                        let max_toi = (dist - 1e-3) as f32;
                        if let Some(toi) = model.mesh.cast_local_ray(&traj_ray, max_toi, true) {
                            if toi > 1e-3 && toi < max_toi {
                                break_here = true;
                            }
                        }
                    }
                    if break_here {
                        flush_pass!();
                    }
                }

                current_pass.push(ToolpathPoint {
                    position: pos,
                    orientation: Unit::new_normalize(v),
                    feed_rate: params.feed_rate,
                    move_type: MoveType::Linear,
                });

                theta += a_step;
            }

            flush_pass!();
            x += x_step;
        }

        if all_points.is_empty() {
            return Ok(vec![]);
        }

        let mut tp = Toolpath::new(tool.id, OperationType::Finishing, "Simultaneous 4-Axis");
        let safe_z = stock.maxs.z as f64 + 20.0;

        for (i, slice) in all_points.into_iter().enumerate() {
            let mut points = slice;
            if i % 2 == 1 { points.reverse(); } // Zig-zag for efficiency.

            // Rapid directly above the first cut point in workpiece Z
            // (NOT at the rotary axis Y = cy). Previous code jumped to
            // (first.x, cy, safe_z) then issued a LeadIn straight to
            // first.position — that LeadIn travels diagonally across
            // the rotary axis and can pass through the part on the way
            // down. Going to (first.x, first.y, safe_z) keeps the
            // approach to a clean vertical descent in workpiece Z.
            let first = &points[0];
            let start_rapid = Point3::new(first.position.x, first.position.y, safe_z);
            tp.points.push(ToolpathPoint {
                position: start_rapid,
                orientation: first.orientation,
                feed_rate: 0.0,
                move_type: MoveType::Rapid,
            });

            for (j, mut pt) in points.into_iter().enumerate() {
                if j == 0 {
                    pt.move_type = MoveType::LeadIn;
                    pt.feed_rate = params.feed_rate * 0.5;
                }
                tp.points.push(pt);
            }

            // Retract straight up from the last cut point in workpiece
            // Z, same rationale as the start rapid.
            let last = tp.points.last().unwrap();
            let end_retract = Point3::new(last.position.x, last.position.y, safe_z);
            tp.points.push(ToolpathPoint {
                position: end_retract,
                orientation: last.orientation,
                feed_rate: 0.0,
                move_type: MoveType::Retract,
            });
        }

        Ok(vec![tp])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{StockShape, WorkpieceModel};
    use parry3d::math::Point as PPoint;
    use parry3d::shape::TriMesh;

    fn cylinder_model() -> WorkpieceModel {
        // Approximate a cylinder with an octagonal cross-section.
        let r = 10.0_f32;
        let len = 40.0_f32;
        let n = 8;
        let mut verts = Vec::new();
        for end in [0.0, len] {
            for i in 0..n {
                let angle = (i as f32 / n as f32) * std::f32::consts::TAU;
                verts.push(PPoint::new(end, r * angle.cos(), r * angle.sin()));
            }
        }
        let mut tris = Vec::new();
        for i in 0..n {
            let next = (i + 1) % n;
            let a = i as u32;
            let b = next as u32;
            let c = (i + n) as u32;
            let d = (next + n) as u32;
            tris.push([a, b, d]);
            tris.push([a, d, c]);
        }
        WorkpieceModel::new(
            TriMesh::new(verts, tris),
            StockShape::BoundingBox {
                margin: nalgebra::Vector3::new(2.0, 5.0, 5.0),
            },
        )
    }

    #[test]
    fn produces_nonempty_toolpath() {
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = Simultaneous4Axis
            .generate(&model, &tool, &machine, &Simultaneous4AxisParams::default())
            .unwrap();
        assert_eq!(paths.len(), 1);
        assert!(!paths[0].points.is_empty());
    }

    #[test]
    fn tool_axis_varies_continuously() {
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = Simultaneous4Axis
            .generate(&model, &tool, &machine, &Simultaneous4AxisParams::default())
            .unwrap();

        // In a simultaneous 4-axis path the tool axis must change between
        // consecutive cutting points (it follows the radial direction as A rotates).
        let cutting: Vec<_> = paths[0].points.iter()
            .filter(|p| p.move_type == MoveType::Linear)
            .collect();
        assert!(cutting.len() >= 2, "need at least 2 linear moves");
        let first = cutting[0].orientation;
        let last = cutting[cutting.len() - 1].orientation;
        let diff = (first.as_ref() - last.as_ref()).norm();
        assert!(diff > 1e-3, "tool axis must vary across the A sweep");
    }

    #[test]
    fn operation_type_is_finishing() {
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = Simultaneous4Axis
            .generate(&model, &tool, &machine, &Simultaneous4AxisParams::default())
            .unwrap();
        assert_eq!(paths[0].operation, OperationType::Finishing);
    }

    #[test]
    fn every_rapid_at_safe_z() {
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = Simultaneous4Axis
            .generate(&model, &tool, &machine, &Simultaneous4AxisParams::default())
            .unwrap();

        let stock = model.stock_aabb();
        let safe_z = stock.maxs.z as f64 + 20.0;

        for pt in &paths[0].points {
            if pt.move_type == MoveType::Rapid || pt.move_type == MoveType::Retract {
                assert!(pt.position.z >= safe_z - 1e-6, "rapid/retract must be at or above safe Z");
            }
        }
    }

    #[test]
    fn params_deserialize_with_missing_fields() {
        let json = r#"{"feed_rate":500.0}"#;
        let p: Simultaneous4AxisParams = serde_json::from_str(json).unwrap();
        assert!((p.step_over_axial - 0.5).abs() < 1e-9);
        assert!((p.angular_resolution_deg - 2.0).abs() < 1e-9);
        assert!((p.tolerance - 0.01).abs() < 1e-9);
    }

    /// A short cylinder with a tall thin spike sticking off one side.
    /// Simulates a Benchy with an exhaust stack: the bulk is roughly
    /// rotational, but at certain (x, θ) the inward radial ray misses
    /// the spike (it sticks out further than the surrounding hull).
    fn cylinder_with_spike_model() -> WorkpieceModel {
        let r = 8.0_f32;
        let len = 20.0_f32;
        let n = 12;
        let mut verts = Vec::new();
        for end in [0.0, len] {
            for i in 0..n {
                let angle = (i as f32 / n as f32) * std::f32::consts::TAU;
                verts.push(PPoint::new(end, r * angle.cos(), r * angle.sin()));
            }
        }
        // Spike: a thin square prism poking +Z further than the hull.
        let spike_x0 = len * 0.5;
        let spike_w = 0.8_f32;
        let spike_top = r + 6.0; // 6 mm taller than the hull
        let base = verts.len() as u32;
        verts.push(PPoint::new(spike_x0 - spike_w, -spike_w * 0.5, r - 0.1)); // 0
        verts.push(PPoint::new(spike_x0 + spike_w, -spike_w * 0.5, r - 0.1)); // 1
        verts.push(PPoint::new(spike_x0 + spike_w,  spike_w * 0.5, r - 0.1)); // 2
        verts.push(PPoint::new(spike_x0 - spike_w,  spike_w * 0.5, r - 0.1)); // 3
        verts.push(PPoint::new(spike_x0 - spike_w, -spike_w * 0.5, spike_top)); // 4
        verts.push(PPoint::new(spike_x0 + spike_w, -spike_w * 0.5, spike_top)); // 5
        verts.push(PPoint::new(spike_x0 + spike_w,  spike_w * 0.5, spike_top)); // 6
        verts.push(PPoint::new(spike_x0 - spike_w,  spike_w * 0.5, spike_top)); // 7

        let mut tris = Vec::new();
        for i in 0..n {
            let next = (i + 1) % n;
            let a = i as u32;
            let b = next as u32;
            let c = (i + n) as u32;
            let d = (next + n) as u32;
            tris.push([a, b, d]);
            tris.push([a, d, c]);
        }
        // Spike faces (just the four sides, no caps — same convention as the hull).
        for &(i, j) in &[(0u32, 1u32), (1, 2), (2, 3), (3, 0)] {
            let a = base + i;
            let b = base + j;
            let c = base + 4 + j;
            let d = base + 4 + i;
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }

        WorkpieceModel::new(
            TriMesh::new(verts, tris),
            StockShape::BoundingBox {
                margin: nalgebra::Vector3::new(2.0, 5.0, 5.0),
            },
        )
    }

    #[test]
    fn rapid_descent_to_first_cut_does_not_cross_part() {
        // Regression: pass-start rapids used to jump to
        // (first.x, cy, safe_z) — i.e. directly above the rotary
        // axis — and then issue a LeadIn straight down to the first
        // cut point. When the first cut was on the BACK side of the
        // rotary that LeadIn travelled diagonally across the rotary
        // axis and right through the part. The fix lifts the rapid
        // directly above the first cut in workpiece XY so the LeadIn
        // becomes a clean vertical descent.
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let paths = Simultaneous4Axis
            .generate(&model, &tool, &machine, &Simultaneous4AxisParams::default())
            .unwrap();
        assert!(!paths.is_empty());

        // For every Rapid→LeadIn transition the XY position must
        // stay the same (the LeadIn is a pure Z descent in workpiece
        // coordinates).
        let pts = &paths[0].points;
        for i in 0..pts.len().saturating_sub(1) {
            if pts[i].move_type == MoveType::Rapid && pts[i + 1].move_type == MoveType::LeadIn {
                let dx = pts[i + 1].position.x - pts[i].position.x;
                let dy = pts[i + 1].position.y - pts[i].position.y;
                assert!(
                    dx.abs() < 1e-6 && dy.abs() < 1e-6,
                    "Rapid→LeadIn travels in XY (dx={dx:.3}, dy={dy:.3}); should be a pure Z descent",
                );
            }
        }
    }

    #[test]
    fn cutting_moves_never_cross_a_missed_feature() {
        // Regression: with the previous logic, when the inward radial
        // ray at one theta missed the spike entirely the strategy
        // simply omitted that point and emitted a `Linear` connecting
        // the next sampled theta — slicing straight through whatever
        // the missed feature was. The fix flushes the in-flight arc
        // into its own pass on every gap, so cuts can only follow
        // contiguous sampled arcs.
        let model = cylinder_with_spike_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let params = Simultaneous4AxisParams {
            stock_to_leave: 1.0,
            angular_resolution_deg: 5.0, // coarse enough to skip across the thin spike
            ..Simultaneous4AxisParams::default()
        };
        let paths = Simultaneous4Axis.generate(&model, &tool, &machine, &params).unwrap();
        assert!(!paths.is_empty());

        // For every consecutive pair of cut points within the same
        // pass (no Rapid/Retract in between), the straight-line
        // trajectory between them must NOT cross the mesh. A
        // diagonal cut across a missed thin feature would.
        let mut prev: Option<&ToolpathPoint> = None;
        for pt in &paths[0].points {
            match pt.move_type {
                MoveType::Linear | MoveType::LeadIn => {
                    if let Some(p) = prev {
                        let dx = pt.position.x - p.position.x;
                        let dy = pt.position.y - p.position.y;
                        let dz = pt.position.z - p.position.z;
                        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                        if dist > 1e-3 {
                            let dir = nalgebra::Vector3::new(
                                (dx / dist) as f32,
                                (dy / dist) as f32,
                                (dz / dist) as f32,
                            );
                            let origin = parry3d::math::Point::new(
                                p.position.x as f32,
                                p.position.y as f32,
                                p.position.z as f32,
                            );
                            let probe = parry3d::query::Ray::new(origin, dir);
                            if let Some(toi) = model.mesh.cast_local_ray(&probe, (dist - 1e-3) as f32, true) {
                                assert!(
                                    toi <= 1e-3 || toi >= (dist - 1e-3) as f32,
                                    "linear cut from ({:.3},{:.3},{:.3}) to ({:.3},{:.3},{:.3}) \
                                     crosses the mesh at toi={toi:.3} (segment length {dist:.3}) — pass linked across a missed feature",
                                    p.position.x, p.position.y, p.position.z,
                                    pt.position.x, pt.position.y, pt.position.z,
                                );
                            }
                        }
                    }
                    prev = Some(pt);
                }
                _ => {
                    prev = None; // pass break
                }
            }
        }
    }

    #[test]
    fn flat_tool_cutter_envelope_stays_outside_part() {
        // Regression: with a flat-end cutter the strategy used to emit
        // `tip = surface + n * stock_to_leave`, which gouged whenever
        // the tool axis tilted away from the local surface normal. The
        // fix emits the spherical-envelope tip so the cutter sphere
        // (radius tool_r centred at tip + axis * tool_r) never crosses
        // the part surface.
        let model = cylinder_model();
        let tool = Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let tool_r = 3.0_f64;
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let params = Simultaneous4AxisParams {
            stock_to_leave: 0.0, // no skin — any gouge will show
            ..Simultaneous4AxisParams::default()
        };
        let paths = Simultaneous4Axis.generate(&model, &tool, &machine, &params).unwrap();
        assert!(!paths.is_empty());

        // Cylinder is centred on +X axis with radius 10. For every
        // emitted cutting point the cutter centre (tip + axis * tool_r)
        // must sit at radial distance ≥ 10 from the X axis (i.e. the
        // cutter sphere doesn't penetrate the cylinder).
        let part_radius = 10.0;
        for pt in &paths[0].points {
            if pt.move_type != MoveType::Linear && pt.move_type != MoveType::LeadIn {
                continue;
            }
            let axis = pt.orientation.into_inner();
            let cy = pt.position.y + axis.y * tool_r;
            let cz = pt.position.z + axis.z * tool_r;
            let r = (cy * cy + cz * cz).sqrt();
            assert!(
                r >= part_radius - 1e-3,
                "cutter sphere centre at radial dist {r:.3} < part radius {part_radius} — gouge",
            );
        }
    }
}
