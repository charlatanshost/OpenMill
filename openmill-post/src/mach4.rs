//! Mach4 post-processor.
//!
//! Mach4 is the successor to Mach3 with proper 5-axis support. Key differences
//! from Mach3: supports G93 inverse-time for continuous 5-axis, uses M6 for
//! tool changes (configurable macro), and has Lua macro scripting. No `%`
//! delimiters or O-numbers.

use anyhow::{Context, Result};
use openmill_core::{
    Coolant, JointSolver, MachineConfig, MoveType, Operation, PostConfig, TableTable, Tool,
    Toolpath, Units,
};

use crate::feed_rate::{inverse_time_feed_from_joints, unreachable_msg};
use crate::traits::{spindle_command_for, PostProcessor};

pub struct Mach4Post;

fn is_indexed_pass(toolpath: &Toolpath) -> bool {
    let Some(first) = toolpath.points.first() else { return true };
    let ref_axis = first.orientation;
    toolpath.points.iter().all(|pt| {
        (pt.orientation.as_ref() - ref_axis.as_ref()).norm() < 1e-6
    })
}

impl PostProcessor for Mach4Post {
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
            out.push(("G94\n".to_string(), None));
        } else {
            out.push(("G93\n".to_string(), None));
        }

        let mut prev: Option<[f64; 5]> = None;

        for (i, pt) in toolpath.points.iter().enumerate() {
            let joints = solver.solve_point(&tt, pt)
                .with_context(|| unreachable_msg(&toolpath.name, i))?;
            let [x, y, z, a, c] = joints;

            match pt.move_type {
                MoveType::Rapid | MoveType::Retract => {
                    out.push((
                        format!("G0 X{x:.4} Y{y:.4} Z{z:.4} A{a:.4} C{c:.4}\n"),
                        Some(i),
                    ));
                }
                MoveType::Linear | MoveType::LeadIn | MoveType::LeadOut => {
                    if indexed {
                        let f = pt.feed_rate.max(1.0);
                        out.push((
                            format!("G1 X{x:.4} Y{y:.4} Z{z:.4} A{a:.4} C{c:.4} F{f:.4}\n"),
                            Some(i),
                        ));
                    } else {
                        let f = match prev {
                            Some(from) => {
                                inverse_time_feed_from_joints(&from, &joints, pt.feed_rate)
                            }
                            None => pt.feed_rate.max(1.0),
                        };
                        out.push((
                            format!("G1 X{x:.4} Y{y:.4} Z{z:.4} A{a:.4} C{c:.4} F{f:.4}\n"),
                            Some(i),
                        ));
                    }
                }
            }

            prev = Some(joints);
        }

        if !indexed {
            out.push(("G94\n".to_string(), None));
        }

        Ok(out)
    }

    fn tool_change(&self, tool: &Tool) -> String {
        let mut s = String::new();
        s.push_str("M5\n");
        s.push_str(&format!("{}\n", Coolant::gcode_off()));
        // Mach4 supports M6 via configurable Lua macro.
        s.push_str(&format!("T{} M6 ({})\n", tool.id, tool.name));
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
    use nalgebra::{Point3, Unit, Vector3};
    use openmill_core::{MoveType, OperationType, Toolpath, ToolpathPoint};

    fn default_machine() -> MachineConfig {
        openmill_core::kinematics::default_trunnion_config()
    }

    #[test]
    fn header_has_no_percent_or_o_number() {
        let hdr = Mach4Post.header(&PostConfig::default());
        assert!(!hdr.contains('%'));
        assert!(!hdr.contains('O'));
        assert!(hdr.contains("G21"));
        assert!(hdr.contains("G90"));
    }

    #[test]
    fn indexed_pass_uses_g94() {
        let post = Mach4Post;
        let mut tp = Toolpath::new(1, OperationType::Roughing, "mach4-indexed");
        tp.points.push(ToolpathPoint::rapid(Point3::new(0.0, 0.0, 10.0)));
        tp.points.push(ToolpathPoint {
            position: Point3::new(10.0, 0.0, 0.0),
            orientation: Vector3::z_axis(),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        });

        let gcode = post.process_toolpath(&tp, &default_machine()).unwrap()
            .into_iter().map(|(s, _)| s).collect::<String>();
        assert!(gcode.contains("G94"));
        assert!(!gcode.contains("G93"));
    }

    #[test]
    fn continuous_5axis_uses_g93() {
        let post = Mach4Post;
        let axis_a = Unit::new_normalize(Vector3::new(0.2, 0.0, 0.98));
        let axis_b = Unit::new_normalize(Vector3::new(-0.2, 0.0, 0.98));

        let mut tp = Toolpath::new(1, OperationType::Finishing, "mach4-5ax");
        tp.points.push(ToolpathPoint {
            position: Point3::new(0.0, 0.0, 5.0),
            orientation: axis_a,
            feed_rate: 0.0,
            move_type: MoveType::Rapid,
        });
        tp.points.push(ToolpathPoint {
            position: Point3::new(10.0, 0.0, 0.0),
            orientation: axis_b,
            feed_rate: 800.0,
            move_type: MoveType::Linear,
        });

        let gcode = post.process_toolpath(&tp, &default_machine()).unwrap()
            .into_iter().map(|(s, _)| s).collect::<String>();
        assert!(gcode.contains("G93"));
        assert!(gcode.contains("G94"), "should restore G94 at end");
    }

    #[test]
    fn tool_change_uses_m6() {
        let tool = openmill_core::Tool::flat_end(5, "10mm flat", 10.0, 25.0);
        let tc = Mach4Post.tool_change(&tool);
        assert!(tc.contains("T5 M6"));
        assert!(tc.contains("G43 H5"));
    }

    #[test]
    fn footer_has_no_percent() {
        let ftr = Mach4Post.footer();
        assert!(ftr.contains("M30"));
        assert!(!ftr.contains('%'));
    }
}
