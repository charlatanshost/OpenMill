use anyhow::Result;
use parry3d::query::RayCast;
use serde::{Deserialize, Serialize};

use crate::kinematics::MachineConfig;
use crate::model::WorkpieceModel;
use crate::tool::Tool;
use crate::toolpath::{OperationType, Toolpath, ToolpathPoint, MoveType};

use super::traits::ToolpathStrategy;

/// Simultaneous 5-axis swarf (flank) milling.
///
/// The side face (flank) of the cutter is held tangent to a ruled surface.
/// Ideal for blades, turbine vanes, and near-vertical ruled walls.
///
/// # Limits of the current ruling extraction
///
/// Rulings are found by casting rays inward from a circle centred on the
/// model's bounding box, one per degree. That only reaches surfaces visible
/// from the centre, so the strategy is limited to **star-convex** walls: a
/// re-entrant pocket, an undercut, or an internal boss shadows itself and its
/// rulings are simply missed (never mis-cut — the raycast returns nothing and
/// the ruling is skipped). Driving swarf from explicit surface geometry rather
/// than a radial scan would lift the restriction.
pub struct Swarf5Axis;

/// Tuning parameters for [`Swarf5Axis`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Swarf5AxisParams {
    /// Top Z level of the wall to swarf [mm].
    pub z_top: f64,
    /// Bottom Z level of the wall to swarf [mm].
    pub z_bottom: f64,
    /// Number of passes along the ruled surface [1..].
    pub num_passes: usize,
    /// Axial step-down between passes [mm].
    pub step_down: f64,
    /// Cutting feed rate [mm/min].
    pub feed_rate: f64,
    /// Compensate for tool overhang / deflection.
    pub overhang_compensation: bool,
}

impl Default for Swarf5AxisParams {
    fn default() -> Self {
        Swarf5AxisParams {
            z_top: 10.0,
            z_bottom: 0.0,
            num_passes: 1,
            step_down: 5.0,
            feed_rate: 500.0,
            overhang_compensation: false,
        }
    }
}

/// Direction to offset a flank-contact point by the tool radius.
///
/// * `hit_normal` — surface normal reported by the raycast, of arbitrary sign.
/// * `outward` — direction from the scan centre toward the ray origin; the
///   true outward normal must point back this way, which is how the sign
///   ambiguity in `hit_normal` is resolved. Getting this wrong offsets the
///   cutter *into* the wall.
/// * `ruling` — unit tool-axis / ruling direction.
///
/// Returns `None` when the face is perpendicular to the ruling (a floor or a
/// roof, not a wall), where no flank contact exists and the projection would
/// otherwise normalize a zero vector into NaNs.
fn flank_offset_dir(
    hit_normal: &nalgebra::Vector3<f32>,
    outward: &nalgebra::Vector3<f64>,
    ruling: &nalgebra::Vector3<f64>,
) -> Option<nalgebra::Vector3<f64>> {
    let mut n = nalgebra::Vector3::new(
        hit_normal.x as f64,
        hit_normal.y as f64,
        hit_normal.z as f64,
    );
    if n.dot(outward) < 0.0 {
        n = -n; // flip to the outward-facing side
    }
    // Strip the component along the ruling: what remains is the in-plane
    // direction the cutter radius spans.
    let perp = n - ruling * n.dot(ruling);
    if perp.norm() < 1e-9 {
        return None;
    }
    Some(perp.normalize())
}

impl ToolpathStrategy for Swarf5Axis {
    type Params = Swarf5AxisParams;

    fn name(&self) -> &str {
        "Swarf 5-Axis"
    }

    fn generate(
        &self,
        model: &WorkpieceModel,
        tool: &Tool,
        _machine: &MachineConfig,
        params: &Swarf5AxisParams,
    ) -> Result<Vec<Toolpath>> {
        use nalgebra::{Point3, Vector3, Unit};
        use parry3d::query::Ray;

        let mut tp = Toolpath::new(
            tool.id,
            OperationType::Finishing,
            "Swarf 5-Axis Finishing",
        );

        let tool_r = tool.shape.diameter() / 2.0;
        let aabb = &model.aabb;
        let center_x = (aabb.mins.x + aabb.maxs.x) as f64 * 0.5;
        let center_y = (aabb.mins.y + aabb.maxs.y) as f64 * 0.5;
        let scan_r = (aabb.maxs.x - aabb.mins.x).max(aabb.maxs.y - aabb.mins.y) as f64 + tool_r + 10.0;
        
        let ang_steps = 360;
        let mut rulings = Vec::new();
        
        for i in 0..=ang_steps {
            let angle = (i as f64).to_radians();
            let dir = Vector3::new(angle.cos(), angle.sin(), 0.0);
            
            // Raycast at top and bottom to find the wall boundaries
            let start_top = Point3::new(center_x, center_y, params.z_top) + dir * scan_r;
            let ray_top = Ray::new(start_top.cast::<f32>(), (-dir).cast::<f32>());
            
            let start_bot = Point3::new(center_x, center_y, params.z_bottom) + dir * scan_r;
            let ray_bot = Ray::new(start_bot.cast::<f32>(), (-dir).cast::<f32>());
            
            if let (Some(hit_top), Some(hit_bot)) = (
                model.mesh.cast_local_ray_and_get_normal(&ray_top, scan_r as f32 * 2.0, true),
                model.mesh.cast_local_ray_and_get_normal(&ray_bot, scan_r as f32 * 2.0, true)
            ) {
                let p_top = ray_top.point_at(hit_top.time_of_impact).cast::<f64>();
                let p_bot = ray_bot.point_at(hit_bot.time_of_impact).cast::<f64>();

                // The ruling direction is also the tool axis for this station.
                let ruling = p_top - p_bot;
                if ruling.norm() < 1e-9 {
                    continue; // degenerate — top and bottom hits coincide
                }
                let u = ruling.normalize();

                // Offset each end by the tool radius to put the *flank* on the
                // wall. The offset must run along the surface normal with the
                // ruling component removed, so it is perpendicular to the tool
                // axis — that perpendicular distance is what the cutter radius
                // actually spans.
                //
                // Flattening the normal into the XY plane instead is only
                // equivalent for a perfectly vertical wall. On a tapered ruled
                // surface the flattened direction is too long by 1/sin(tilt),
                // so the wall is systematically over- or under-cut by an error
                // that grows with the tilt.
                let (Some(n_top), Some(n_bot)) = (
                    flank_offset_dir(&hit_top.normal, &dir, &u),
                    flank_offset_dir(&hit_bot.normal, &dir, &u),
                ) else {
                    continue; // face is perpendicular to the ruling — not a wall
                };

                let contact_top = p_top + n_top * tool_r;
                let contact_bot = p_bot + n_bot * tool_r;

                rulings.push((contact_top, contact_bot));
            }
        }
        
        if rulings.is_empty() {
            // No flank-contact points found — return the empty toolpath rather
            // than an empty Vec so the UI's G-code terminal still shows the
            // post-detected mode header instead of vanishing.
            return Ok(vec![tp]);
        }

        let safe_z = params.z_top.max(params.z_bottom) + 10.0;
        
        // Initial rapid to start
        let first_ruling = rulings[0];
        tp.points.push(ToolpathPoint {
            position: Point3::new(first_ruling.0.x, first_ruling.0.y, safe_z),
            orientation: Vector3::z_axis(),
            feed_rate: 0.0,
            move_type: MoveType::Rapid,
        });

        // Generate passes. If step_down is provided, we can do multiple axial levels.
        // For simple swarf, we usually do one pass at the bottom, but the tool side 
        // contacts the whole ruling.
        let wall_height = (params.z_top - params.z_bottom).abs();
        let num_axial_passes = if params.step_down > 0.0 {
            (wall_height / params.step_down).ceil() as usize
        } else {
            1
        };

        for pass in 1..=num_axial_passes {
            let t_axial = pass as f64 / num_axial_passes as f64;

            // Compute the start position of this pass (first ruling at the
            // interpolated axial height) so we can rapid-over to it at
            // safe-Z before the first cut. Without this the LeadIn would
            // fly diagonally from safe-Z straight into the wall mid-height.
            let (top0, bot0) = rulings[0];
            let start_pos = bot0.coords.lerp(&top0.coords, 1.0 - t_axial);
            tp.points.push(ToolpathPoint {
                position: Point3::new(start_pos.x, start_pos.y, safe_z),
                orientation: Vector3::z_axis(),
                feed_rate: 0.0,
                move_type: MoveType::Rapid,
            });

            for (idx, (top, bot)) in rulings.iter().enumerate() {
                let tool_axis = Unit::new_normalize(top - bot);
                // The tool tip position for a flank cut is interpolated along the ruling
                let pos = bot.coords.lerp(&top.coords, 1.0 - t_axial);

                tp.points.push(ToolpathPoint {
                    position: Point3::from(pos),
                    orientation: tool_axis,
                    feed_rate: if idx == 0 { params.feed_rate * 0.5 } else { params.feed_rate },
                    move_type: if idx == 0 { MoveType::LeadIn } else { MoveType::Linear },
                });
            }

            // Retract if there are more passes
            if pass < num_axial_passes {
                let last = tp.points.last().unwrap().position;
                tp.points.push(ToolpathPoint {
                    position: Point3::new(last.x, last.y, safe_z),
                    orientation: Vector3::z_axis(),
                    feed_rate: 0.0,
                    move_type: MoveType::Retract,
                });
            }
        }

        // Final retract
        let last = tp.points.last().unwrap().position;
        tp.points.push(ToolpathPoint {
            position: Point3::new(last.x, last.y, safe_z),
            orientation: Vector3::z_axis(),
            feed_rate: 0.0,
            move_type: MoveType::Retract,
        });

        Ok(vec![tp])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{StockShape, WorkpieceModel};
    use parry3d::math::Point as PPoint;
    use parry3d::shape::TriMesh;

    /// A simple closed wall — four-sided pyramid trunk so the swarf
    /// raycaster finds rulings all around.
    fn wall_model() -> WorkpieceModel {
        let verts = vec![
            PPoint::new(-5.0, -5.0, 0.0), PPoint::new( 5.0, -5.0, 0.0),
            PPoint::new( 5.0,  5.0, 0.0), PPoint::new(-5.0,  5.0, 0.0),
            PPoint::new(-5.0, -5.0, 10.0), PPoint::new( 5.0, -5.0, 10.0),
            PPoint::new( 5.0,  5.0, 10.0), PPoint::new(-5.0,  5.0, 10.0),
        ];
        let tris = vec![
            [0u32, 1, 5], [0, 5, 4],
            [1, 2, 6], [1, 6, 5],
            [2, 3, 7], [2, 7, 6],
            [3, 0, 4], [3, 4, 7],
        ];
        WorkpieceModel::new(
            TriMesh::new(verts, tris),
            StockShape::BoundingBox {
                margin: nalgebra::Vector3::new(2.0, 2.0, 2.0),
            },
        )
    }

    /// A tapered wall must be offset along the true (3D) normal.
    ///
    /// Regression: the offset direction used to have its Z zeroed, which is
    /// only correct for a vertical wall. On a wall leaning by θ the flattened
    /// direction is longer than the real perpendicular by 1/cos θ, so the
    /// cutter was pushed too far out — an undercut that grows with the tilt.
    #[test]
    fn tapered_wall_offsets_along_true_normal() {
        use nalgebra::Vector3;

        // Wall leaning 30° from vertical, running along +Y; outward is +X.
        // Ruling (tool axis) = (sin30, 0, cos30), outward normal = (cos30, 0, −sin30).
        let t = 30_f64.to_radians();
        let ruling = Vector3::new(t.sin(), 0.0, t.cos());
        let normal = nalgebra::Vector3::new(t.cos() as f32, 0.0, -t.sin() as f32);
        let outward = Vector3::new(1.0, 0.0, 0.0);

        let d = flank_offset_dir(&normal, &outward, &ruling).unwrap();

        // Exactly the surface normal, and exactly perpendicular to the axis.
        assert!((d.x - t.cos()).abs() < 1e-12, "x = {}", d.x);
        assert!((d.z + t.sin()).abs() < 1e-12, "z = {}", d.z);
        assert!(d.dot(&ruling).abs() < 1e-12, "offset must be ⊥ to the tool axis");

        // The old flattened direction was (1, 0, 0): out by cos30 ≈ 0.866 in
        // the wall-normal direction, i.e. 13% of the tool radius.
        let flattened = Vector3::new(1.0, 0.0, 0.0);
        assert!(
            (flattened.dot(&d) - 1.0).abs() > 0.1,
            "flattening should differ measurably on a 30° wall"
        );
    }

    /// A vertical wall is the case flattening got right — behaviour there is
    /// unchanged.
    #[test]
    fn vertical_wall_offset_matches_flattened_normal() {
        use nalgebra::Vector3;
        let ruling = Vector3::new(0.0, 0.0, 1.0);
        let normal = nalgebra::Vector3::new(1.0f32, 0.0, 0.0);
        let d = flank_offset_dir(&normal, &Vector3::new(1.0, 0.0, 0.0), &ruling).unwrap();
        assert!((d - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
    }

    /// An inward-facing normal is flipped rather than trusted — otherwise the
    /// tool is offset into the part by a full radius.
    #[test]
    fn inward_facing_normal_is_flipped_outward() {
        use nalgebra::Vector3;
        let ruling = Vector3::new(0.0, 0.0, 1.0);
        let inward = nalgebra::Vector3::new(-1.0f32, 0.0, 0.0);
        let d = flank_offset_dir(&inward, &Vector3::new(1.0, 0.0, 0.0), &ruling).unwrap();
        assert!(d.x > 0.0, "offset must point away from the part, got {d:?}");
    }

    /// A floor has no flank contact and is skipped, not turned into NaNs.
    #[test]
    fn face_perpendicular_to_ruling_is_skipped() {
        use nalgebra::Vector3;
        let ruling = Vector3::new(0.0, 0.0, 1.0);
        let floor = nalgebra::Vector3::new(0.0f32, 0.0, 1.0);
        assert!(flank_offset_dir(&floor, &Vector3::new(0.0, 0.0, 1.0), &ruling).is_none());
    }

    #[test]
    fn between_pass_first_move_is_rapid_at_safe_z() {
        // Regression: multi-axial-pass swarf used to start each new pass
        // with a LeadIn directly from safe-Z to a mid-height point on the
        // wall, slicing diagonally through the part.
        let model = wall_model();
        let tool = crate::tool::Tool::flat_end(1, "6mm flat", 6.0, 20.0);
        let machine = crate::kinematics::default_machines::default_trunnion_config();
        let params = Swarf5AxisParams {
            z_top: 10.0, z_bottom: 0.0,
            num_passes: 1, step_down: 2.5, // forces 4 axial passes
            feed_rate: 500.0,
            overhang_compensation: false,
        };
        let paths = Swarf5Axis.generate(&model, &tool, &machine, &params).unwrap();
        assert!(!paths.is_empty());
        let tp = &paths[0];
        let safe_z = params.z_top.max(params.z_bottom) + 10.0;

        // After every Retract there must be either end-of-toolpath or a
        // Rapid (not a LeadIn) at safe_z.
        for i in 0..tp.points.len().saturating_sub(1) {
            if tp.points[i].move_type == MoveType::Retract {
                let next = &tp.points[i + 1];
                assert!(
                    next.move_type == MoveType::Rapid,
                    "expected Rapid after Retract, got {:?} (regression: \
                     bare LeadIn would slice into the wall)",
                    next.move_type,
                );
                assert!(
                    (next.position.z - safe_z).abs() < 1e-6,
                    "the linking Rapid should sit at safe_z={safe_z}, got {}",
                    next.position.z,
                );
            }
        }
    }
}

