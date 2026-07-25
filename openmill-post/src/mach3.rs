//! Mach3 post-processor.
//!
//! Mach3 is a Windows-based hobbyist CNC controller. Key dialect differences:
//! - No `%` tape delimiters, no `O`-number.
//! - `M0` pause for manual tool change (no carousel M6).
//! - `G43 H<n>` for tool-length compensation.
//! - **No G93 inverse-time** — continuous 5-axis is emitted as joint-space
//!   A/C with G94 per-segment F values. Approximate, but matches what most
//!   Mach3 5-axis setups expect.

use anyhow::{Context, Result};
use openmill_core::{
    Coolant, JointSolver, MachineConfig, MoveType, Operation, PostConfig, TableTable, Tool,
    Toolpath, Units,
};

use crate::feed_rate::unreachable_msg;
use crate::traits::{spindle_command_for, PostProcessor};

pub struct Mach3Post;

fn is_indexed_pass(toolpath: &Toolpath) -> bool {
    let Some(first) = toolpath.points.first() else { return true };
    let ref_axis = first.orientation;
    toolpath.points.iter().all(|pt| {
        (pt.orientation.as_ref() - ref_axis.as_ref()).norm() < 1e-6
    })
}

impl PostProcessor for Mach3Post {
    fn header(&self, config: &PostConfig) -> String {
        let unit_code = match config.units {
            Units::Metric   => "G21",
            Units::Imperial => "G20",
        };
        format!("{unit_code}\nG90 G17 G40 G49 G80\n{}\n", config.work_offset)
    }

    fn process_toolpath(
        &self,
        toolpath: &Toolpath,
        machine: &MachineConfig,
    ) -> Result<Vec<(String, Option<usize>)>> {
        let tt = TableTable::new(machine.clone())?;
        // One solver for the whole toolpath keeps A/C continuous across it.
        let mut solver = JointSolver::new(&tt);
        let mut out = Vec::new();

        let indexed = is_indexed_pass(toolpath);

        out.push((format!("({})\n", toolpath.name), None));

        if indexed {
            if let Some(first) = toolpath.points.first() {
                let [_x, _y, _z, a, c] = solver.clone().solve_point(&tt, first)
                    .with_context(|| unreachable_msg(&toolpath.name, 0))?;
                if a.abs() > 1e-3 || c.abs() > 1e-3 {
                    out.push((
                        format!("G0 A{a:.4} C{c:.4}\n"),
                        None,
                    ));
                }
            }
        } else {
            // Mach3 has no G93 — warn the operator in the output.
            out.push(("(WARNING: Mach3 lacks G93 — continuous 5-axis feed is approximate)\n".to_string(), None));
        }

        for (i, pt) in toolpath.points.iter().enumerate() {
            let [x, y, z, a, c] = solver.solve_point(&tt, pt)
                .with_context(|| unreachable_msg(&toolpath.name, i))?;

            match pt.move_type {
                MoveType::Rapid | MoveType::Retract => {
                    out.push((
                        format!("G0 X{x:.4} Y{y:.4} Z{z:.4} A{a:.4} C{c:.4}\n"),
                        Some(i),
                    ));
                }
                MoveType::Linear | MoveType::LeadIn | MoveType::LeadOut => {
                    let f = pt.feed_rate.max(1.0);
                    out.push((
                        format!("G1 X{x:.4} Y{y:.4} Z{z:.4} A{a:.4} C{c:.4} F{f:.1}\n"),
                        Some(i),
                    ));
                }
            }
        }

        Ok(out)
    }

    fn tool_change(&self, tool: &Tool) -> String {
        let mut s = String::new();
        s.push_str("M5\n");
        s.push_str(&format!("{}\n", Coolant::gcode_off()));
        s.push_str(&format!("M0 (Insert Tool T{}: {})\n", tool.id, tool.name));
        s.push_str(&format!("G43 H{}\n", tool.id));
        if let Some(extra) = &tool.tool_change_gcode {
            for line in extra.lines() {
                let line = line.trim_end();
                if !line.is_empty() {
                    s.push_str(line);
                    s.push('\n');
                }
            }
        }
        s
    }

    fn op_preamble(&self, op: &Operation, _tool: &Tool) -> String {
        let mut s = String::new();
        s.push_str(&format!("({})\n", op.name));
        if op.spindle_speed > 0.0 {
            s.push_str(&format!("{} S{:.0}\n", spindle_command_for(op), op.spindle_speed));
        }
        if let Some(code) = op.coolant.gcode_on() {
            s.push_str(code);
            s.push('\n');
        }
        for line in op.gcode_command.lines() {
            let line = line.trim_end();
            if !line.is_empty() {
                s.push_str(line);
                s.push('\n');
            }
        }
        s
    }

    fn op_postamble(&self, _op: &Operation) -> String {
        format!("{}\n", Coolant::gcode_off())
    }

    fn footer(&self) -> String {
        "M5\nM9\nM30\n".to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use openmill_core::{MoveType, OperationType, Toolpath, ToolpathPoint};

    fn default_machine() -> MachineConfig {
        openmill_core::kinematics::default_trunnion_config()
    }

    #[test]
    fn header_has_no_percent_or_o_number() {
        let post = Mach3Post;
        let hdr = post.header(&PostConfig::default());
        assert!(!hdr.contains('%'));
        assert!(!hdr.contains('O'));
        assert!(hdr.contains("G21"));
        assert!(hdr.contains("G90"));
    }

    #[test]
    fn never_emits_g93() {
        let post = Mach3Post;
        let mut tp = Toolpath::new(1, OperationType::Roughing, "mach3-cut");
        tp.points.push(ToolpathPoint::rapid(Point3::new(0.0, 0.0, 10.0)));
        tp.points.push(ToolpathPoint {
            position: Point3::new(10.0, 0.0, 0.0),
            orientation: Vector3::z_axis(),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        });

        let gcode = post.process_toolpath(&tp, &default_machine()).unwrap()
            .into_iter().map(|(s, _)| s).collect::<String>();
        assert!(!gcode.contains("G93"), "Mach3 must never emit G93");
    }

    #[test]
    fn tool_change_uses_m0_not_m6() {
        let post = Mach3Post;
        let tool = openmill_core::Tool::flat_end(3, "6mm flat", 6.0, 20.0);
        let tc = post.tool_change(&tool);
        assert!(tc.contains("M0"));
        assert!(tc.contains("G43 H3"));
        assert!(!tc.contains("M6"));
    }

    #[test]
    fn footer_has_no_percent() {
        let ftr = Mach3Post.footer();
        assert!(ftr.contains("M30"));
        assert!(!ftr.contains('%'));
    }
}
