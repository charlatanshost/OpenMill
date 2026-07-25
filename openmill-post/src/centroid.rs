//! Centroid CNC post-processor.
//!
//! Centroid (Acorn / Oak / Allin1DC) is a popular small-shop controller.
//! Dialect is Fanuc-like but without TCPM: tool axis is always emitted as
//! joint-space A/C. Uses `%` + O-number framing, sequence-numbered blocks,
//! `G43 H<n>` for tool-length comp, and `G28 G91 Z0` for safe-Z retract
//! before tool changes.

use anyhow::{Context, Result};
use openmill_core::{
    Coolant, JointSolver, MachineConfig, MoveType, Operation, PostConfig, TableTable, Tool,
    Toolpath, Units,
};

use crate::feed_rate::{inverse_time_feed_from_joints, unreachable_msg};
use crate::traits::{spindle_command_for, PostProcessor};

pub struct CentroidPost;

struct SeqNum(u32);
impl SeqNum {
    fn new() -> Self { Self(10) }
    fn next(&mut self) -> u32 { let n = self.0; self.0 += 10; n }
}

fn is_indexed_pass(toolpath: &Toolpath) -> bool {
    let Some(first) = toolpath.points.first() else { return true };
    let ref_axis = first.orientation;
    toolpath.points.iter().all(|pt| {
        (pt.orientation.as_ref() - ref_axis.as_ref()).norm() < 1e-6
    })
}

impl PostProcessor for CentroidPost {
    fn header(&self, config: &PostConfig) -> String {
        let unit_code = match config.units {
            Units::Metric   => "G21",
            Units::Imperial => "G20",
        };
        format!(
            "%\nO{:04}\nG17 {unit_code} G40 G49 G80 G90\n{}\n",
            config.program_number, config.work_offset,
        )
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
        let mut n = SeqNum::new();

        let indexed = is_indexed_pass(toolpath);

        out.push((format!("({})\n", toolpath.name), None));

        if indexed {
            if let Some(first) = toolpath.points.first() {
                let [_x, _y, _z, a, c] = solver.clone().solve_point(&tt, first)
                    .with_context(|| unreachable_msg(&toolpath.name, 0))?;
                if a.abs() > 1e-3 || c.abs() > 1e-3 {
                    out.push((
                        format!("N{} G0 A{:.3} C{:.3}\n", n.next(), a, c),
                        None,
                    ));
                }
            }
            out.push((format!("N{} G94\n", n.next()), None));
        } else {
            out.push((format!("N{} G93\n", n.next()), None));
        }

        let mut prev: Option<[f64; 5]> = None;

        for (i, pt) in toolpath.points.iter().enumerate() {
            let joints = solver.solve_point(&tt, pt)
                .with_context(|| unreachable_msg(&toolpath.name, i))?;
            let [x, y, z, a, c] = joints;

            match pt.move_type {
                MoveType::Rapid | MoveType::Retract => {
                    out.push((
                        format!("N{} G0 X{x:.3} Y{y:.3} Z{z:.3} A{a:.3} C{c:.3}\n", n.next()),
                        Some(i),
                    ));
                }
                MoveType::Linear | MoveType::LeadIn | MoveType::LeadOut => {
                    if indexed {
                        let f = pt.feed_rate.max(1.0);
                        out.push((
                            format!("N{} G1 X{x:.3} Y{y:.3} Z{z:.3} A{a:.3} C{c:.3} F{f:.1}\n", n.next()),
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
                            format!("N{} G1 X{x:.3} Y{y:.3} Z{z:.3} A{a:.3} C{c:.3} F{f:.1}\n", n.next()),
                            Some(i),
                        ));
                    }
                }
            }

            prev = Some(joints);
        }

        if !indexed {
            out.push((format!("N{} G94\n", n.next()), None));
        }

        Ok(out)
    }

    fn tool_change(&self, tool: &Tool) -> String {
        let mut s = String::new();
        s.push_str("M9\n");
        s.push_str("M5\n");
        s.push_str("G28 G91 Z0\n");
        s.push_str("G90\n");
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
        // Centroid rigid tapping: same M29 convention as Fanuc.
        if op.strategy == "Tapping" {
            let rigid = op.params.get("tap_mode")
                .and_then(|v| v.as_str())
                .map(|s| s == "rigid")
                .unwrap_or(true);
            if rigid && op.spindle_speed > 0.0 {
                s.push_str(&format!("M29 S{:.0}\n", op.spindle_speed));
            }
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
        "M5\nM9\nM30\n%\n".to_string()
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
    fn header_has_percent_and_o_number() {
        let hdr = CentroidPost.header(&PostConfig::default());
        assert!(hdr.starts_with('%'));
        assert!(hdr.contains("O1000"));
        assert!(hdr.contains("G17"));
        assert!(hdr.contains("G90"));
    }

    #[test]
    fn blocks_are_sequence_numbered() {
        let post = CentroidPost;
        let mut tp = Toolpath::new(1, OperationType::Roughing, "centroid");
        tp.points.push(ToolpathPoint::rapid(Point3::new(0.0, 0.0, 10.0)));
        tp.points.push(ToolpathPoint {
            position: Point3::new(10.0, 0.0, 0.0),
            orientation: Vector3::z_axis(),
            feed_rate: 1000.0,
            move_type: MoveType::Linear,
        });

        let gcode = post.process_toolpath(&tp, &default_machine()).unwrap()
            .into_iter().map(|(s, _)| s).collect::<String>();
        for line in gcode.lines() {
            if line.contains(" G0 ") || line.contains(" G1 ") {
                assert!(line.starts_with('N'), "motion line missing N-word: {line}");
            }
        }
    }

    #[test]
    fn continuous_5axis_uses_g93_joint_space() {
        let post = CentroidPost;
        let axis_a = Unit::new_normalize(Vector3::new(0.2, 0.0, 0.98));
        let axis_b = Unit::new_normalize(Vector3::new(-0.2, 0.0, 0.98));

        let mut tp = Toolpath::new(1, OperationType::Finishing, "centroid-5ax");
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
        // Joint-space, not TCPM — should have A/C, not I/J/K.
        let g1_line = gcode.lines().find(|l| l.contains("G1 ")).unwrap();
        assert!(g1_line.contains(" A"), "Centroid uses joint-space A/C: {g1_line}");
        assert!(!g1_line.contains(" I"), "Centroid should not emit TCPM I/J/K: {g1_line}");
    }

    #[test]
    fn tool_change_retracts_z_before_swap() {
        let tool = openmill_core::Tool::flat_end(4, "8mm flat", 8.0, 22.0);
        let tc = CentroidPost.tool_change(&tool);
        assert!(tc.contains("G28 G91 Z0"));
        assert!(tc.contains("T4 M6"));
        assert!(tc.contains("G43 H4"));
    }

    #[test]
    fn rigid_tap_emits_m29() {
        let post = CentroidPost;
        let tool = openmill_core::Tool::flat_end(1, "M6 tap", 6.0, 20.0);
        let op = openmill_core::Operation {
            name: "Tapping".into(),
            tool_id: 1,
            strategy: "Tapping".into(),
            params: serde_json::json!({ "tap_mode": "rigid" }),
            spindle_speed: 600.0,
            feed_rate: 600.0,
            plunge_rate: 200.0,
            coolant: openmill_core::Coolant::None,
            gcode_command: String::new(),
            stock_to_leave: 0.0,
            leads: openmill_core::LeadConfig::default(),
            enabled: true,
        };
        let pre = post.op_preamble(&op, &tool);
        assert!(pre.contains("M29 S600"), "rigid tap should emit M29: {pre}");
    }

    #[test]
    fn footer_ends_with_percent() {
        let ftr = CentroidPost.footer();
        assert!(ftr.contains("M30"));
        assert!(ftr.contains('%'));
    }
}
