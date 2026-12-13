//! 面取りの setback が隣の稜の長さとちょうど等しい形（HANDOVER 4-993、`ZENITH_CHAMFER_FLUSH=1`）。
//!
//! 直方体 20×30×40 の原点の角で、x の稜を面取り 2 にすると、y の稜は y=2 から始まり、
//! その端の隣の稜（1 本目の面取りの端、長さ 2）は y の稜の面取り 2 でちょうど潰れる。
//! 口オンでは潰れる稜を落として頂点をまとめ、削れは 2 つの三角柱の和
//! 40 + 60 − 8/3（重なりは ∫₀² (2−z)² dz）と一致する。

use zenith_algo::{BlendKind, EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn volume(s: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(s, &TessellationParams { u_divisions: 64, v_divisions: 64 })
}

fn axis_edge(s: &Solid, axis: usize) -> Option<u64> {
    for f in &s.outer_shell.faces {
        for o in &f.outer_wire.edges {
            let (a, b) = (o.edge.start_vertex.point, o.edge.end_vertex.point);
            let (a, b) = ([a.x, a.y, a.z], [b.x, b.y, b.z]);
            if (0..3).filter(|&k| k != axis).all(|k| a[k].abs() < 1e-6 && b[k].abs() < 1e-6) && (a[axis] - b[axis]).abs() > 1.0 {
                return Some(o.edge.id);
            }
        }
    }
    None
}

#[test]
fn second_chamfer_collapses_the_first_ones_end() {
    let start = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let kind = BlendKind::Chamfer { distance: 2.0 };
    let s = EdgeBlender::blend_edge(&start, axis_edge(&start, 0).unwrap(), kind).unwrap().0;
    let y = axis_edge(&s, 1).unwrap();

    std::env::set_var("ZENITH_CHAMFER_FLUSH", "0");
    assert!(EdgeBlender::blend_edge(&s, y, kind).is_err(), "port off refuses");

    std::env::set_var("ZENITH_CHAMFER_FLUSH", "1");
    let (after, report) = EdgeBlender::blend_edge(&s, y, kind).unwrap();
    let cut = volume(&s) - volume(&after);
    assert!((cut - report.predicted_removed_volume).abs() <= 1e-9 * cut, "cut {cut} predicted {}", report.predicted_removed_volume);
    let total = volume(&start) - volume(&after);
    let ideal = 40.0 + 60.0 - 8.0 / 3.0;
    assert!((total - ideal).abs() <= 1e-9 * ideal, "total {total} ideal {ideal}");
    // 長さ 0 の稜は残らない
    for f in &after.outer_shell.faces {
        for o in &f.outer_wire.edges {
            assert!((o.edge.start_vertex.point - o.edge.end_vertex.point).norm() > 1e-6);
        }
    }
    std::env::remove_var("ZENITH_CHAMFER_FLUSH");
}
