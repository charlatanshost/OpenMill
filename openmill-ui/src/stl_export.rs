//! Binary-STL writer for the iso-surface mesh produced by the
//! marching-cubes compute shader.
//!
//! The MC pipeline writes 9 floats per vertex
//! (position.xyz + normal.xyz + color.xyz) in triangle order — every
//! three consecutive vertices belong to one triangle. This module
//! reformats that into standard binary STL:
//!
//! ```text
//! offset  size   field
//! 0       80     ASCII header (any text)
//! 80      4      u32 triangle count
//! per tri 50     normal.xyz (3 × f32) + v0.xyz + v1.xyz + v2.xyz (9 × f32) + u16 attribute
//! ```
//!
//! STL is the de-facto exchange format for "here's the shape of the
//! stock after machining" — every CAM viewer, FreeCAD's Mesh
//! workbench, and most slicers consume it.
//!
//! The vertices come from a GPU readback; their coordinates are
//! already in **workpiece millimetres** (the same frame the
//! voxel-volume shader uses), so the file is millimetre-accurate
//! without any unit conversion.

use std::io::{BufWriter, Write};
use std::path::Path;

/// Vertex stride from `MarchingCubes::FLOATS_PER_VERTEX`. Kept as a
/// local constant so the writer doesn't depend on the
/// `marching_cubes` module's internals.
const FLOATS_PER_VERTEX: usize = 9;

/// Write a binary STL of the iso-surface mesh to `path`.
///
/// `vertex_data` is the raw downloaded float array — 9 floats per
/// vertex, triangles consecutive. Returns the number of triangles
/// written so the caller can log it.
pub fn write_binary_stl(
    path: &Path,
    vertex_data: &[f32],
) -> std::io::Result<usize> {
    let file = std::fs::File::create(path)?;
    let mut w = BufWriter::new(file);

    // ── 80-byte header ────────────────────────────────────────
    let mut header = [0u8; 80];
    let banner = b"OpenMill carved stock - exported as binary STL";
    let n = banner.len().min(header.len());
    header[..n].copy_from_slice(&banner[..n]);
    w.write_all(&header)?;

    // ── Triangle count placeholder; rewritten at end ─────────
    let vertex_count = vertex_data.len() / FLOATS_PER_VERTEX;
    let triangle_count = (vertex_count / 3) as u32;
    w.write_all(&triangle_count.to_le_bytes())?;

    // ── Triangles ────────────────────────────────────────────
    for tri in 0..triangle_count as usize {
        let base = tri * 3 * FLOATS_PER_VERTEX;
        let v: [[f32; 9]; 3] = [
            slice_to_arr9(&vertex_data[base..base + FLOATS_PER_VERTEX]),
            slice_to_arr9(&vertex_data[base + FLOATS_PER_VERTEX..base + 2 * FLOATS_PER_VERTEX]),
            slice_to_arr9(&vertex_data[base + 2 * FLOATS_PER_VERTEX..base + 3 * FLOATS_PER_VERTEX]),
        ];

        // Triangle normal: average the three per-vertex normals
        // and re-normalise. Falls back to a face-normal from the
        // positions if the averaged vector is degenerate (e.g. the
        // MC shader emitted three zero normals for an exactly-flat
        // cell — rare but possible at the stock boundary).
        let mut nx = (v[0][3] + v[1][3] + v[2][3]) / 3.0;
        let mut ny = (v[0][4] + v[1][4] + v[2][4]) / 3.0;
        let mut nz = (v[0][5] + v[1][5] + v[2][5]) / 3.0;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len < 1e-6 {
            // Compute face normal from positions: (v1 - v0) × (v2 - v0).
            let ax = v[1][0] - v[0][0];
            let ay = v[1][1] - v[0][1];
            let az = v[1][2] - v[0][2];
            let bx = v[2][0] - v[0][0];
            let by = v[2][1] - v[0][1];
            let bz = v[2][2] - v[0][2];
            nx = ay * bz - az * by;
            ny = az * bx - ax * bz;
            nz = ax * by - ay * bx;
            let l = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
            nx /= l;
            ny /= l;
            nz /= l;
        } else {
            nx /= len;
            ny /= len;
            nz /= len;
        }

        w.write_all(&nx.to_le_bytes())?;
        w.write_all(&ny.to_le_bytes())?;
        w.write_all(&nz.to_le_bytes())?;

        for vi in 0..3 {
            w.write_all(&v[vi][0].to_le_bytes())?;
            w.write_all(&v[vi][1].to_le_bytes())?;
            w.write_all(&v[vi][2].to_le_bytes())?;
        }

        // 2-byte attribute (always 0).
        w.write_all(&[0u8, 0u8])?;
    }

    w.flush()?;
    Ok(triangle_count as usize)
}

fn slice_to_arr9(s: &[f32]) -> [f32; 9] {
    [s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8]]
}

// ── Tests ───────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    /// Minimal sanity check: one triangle in, one triangle out, file
    /// size matches the binary STL spec (84 + 50 bytes).
    #[test]
    fn writes_single_triangle() {
        let verts = vec![
            // v0
            0.0, 0.0, 0.0,  0.0, 0.0, 1.0,  1.0, 1.0, 1.0,
            // v1
            1.0, 0.0, 0.0,  0.0, 0.0, 1.0,  1.0, 1.0, 1.0,
            // v2
            0.0, 1.0, 0.0,  0.0, 0.0, 1.0,  1.0, 1.0, 1.0,
        ];
        let path = std::env::temp_dir().join("openmill_stl_writer_test.stl");
        let count = write_binary_stl(&path, &verts).expect("write");
        assert_eq!(count, 1);
        let bytes = std::fs::read(&path).expect("read");
        assert_eq!(bytes.len(), 84 + 50, "header + count + one triangle");
        // Count word at offset 80 must be 1.
        let count_word = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
        assert_eq!(count_word, 1);
        // Last 2 bytes are the attribute u16 (must be zero).
        assert_eq!(&bytes[bytes.len() - 2..], &[0, 0]);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn empty_input_writes_empty_stl() {
        let path = std::env::temp_dir().join("openmill_stl_empty_test.stl");
        let count = write_binary_stl(&path, &[]).expect("write");
        assert_eq!(count, 0);
        let bytes = std::fs::read(&path).expect("read");
        // 80-byte header + 4-byte triangle count, nothing else.
        assert_eq!(bytes.len(), 84);
        let _ = std::fs::remove_file(&path);
    }
}
