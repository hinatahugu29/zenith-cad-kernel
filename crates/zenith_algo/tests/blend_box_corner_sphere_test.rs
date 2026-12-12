//! 同じ大きさのフィレットが直方体の角で出会う形（HANDOVER 4-992）。
//!
//! 直方体 20×30×40 の原点の角の 3 本の稜を半径 2 で丸める。2 本目の `blend_edge` は、
//! 1 本目の帯の端の四分円を伝って z の稜まで鎖で丸め、角に球の面を置く。
//! 削れの合計は閉じた式 (4−π)·(18+28+38) + 8 − (4/3)π と一致する。

use zenith_algo::{BlendKind, EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_tess::TessellationParams;
use zenith_topo::{FaceGeometry, Solid};

fn volume(s: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(s, &TessellationParams { u_divisions: 64, v_divisions: 64 })
}

/// 座標軸 `axis` に沿い、ほかの 2 つの座標が 0 の稜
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
fn equal_fillets_meet_in_a_sphere_corner() {
    let r = 2.0;
    let mut s = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let start = volume(&s);
    for axis in 0..2 {
        let id = axis_edge(&s, axis).expect("edge");
        let before = volume(&s);
        let (after, report) = EdgeBlender::blend_edge(&s, id, BlendKind::Fillet { radius: r }).unwrap();
        let cut = before - volume(&after);
        let rel = (cut - report.predicted_removed_volume) / report.predicted_removed_volume;
        assert!(rel.abs() <= 1e-9, "axis {axis}: cut {cut} predicted {}", report.predicted_removed_volume);
        s = after;
    }
    // 2 本目が z の稜まで丸めたので、角の z の稜はもう無い
    assert!(axis_edge(&s, 2).is_none());
    let pi = std::f64::consts::PI;
    let ideal = (4.0 - pi) * (18.0 + 28.0 + 38.0) + 8.0 - 4.0 / 3.0 * pi;
    let total = start - volume(&s);
    assert!(((total - ideal) / ideal).abs() <= 1e-9, "total {total} ideal {ideal}");
    // 角の面は中心 (2,2,2)・半径 2 の球
    let mut spheres = 0;
    for f in &s.outer_shell.faces {
        let FaceGeometry::Nurbs(n) = &f.geometry else { continue };
        let b = n.bounding_box();
        if b.max.x > r + 1e-9 || b.max.y > r + 1e-9 || b.max.z > r + 1e-9 {
            continue;
        }
        let ((u0, u1), (v0, v1)) = n.param_range();
        for i in 0..=20 {
            for j in 0..=20 {
                let p = n.evaluate(u0 + (u1 - u0) * i as f64 / 20.0, v0 + (v1 - v0) * j as f64 / 20.0);
                let d = ((p.x - r).powi(2) + (p.y - r).powi(2) + (p.z - r).powi(2)).sqrt();
                assert!((d - r).abs() <= 1e-12, "sphere dev {}", d - r);
            }
        }
        spheres += 1;
    }
    assert_eq!(spheres, 1);
}
