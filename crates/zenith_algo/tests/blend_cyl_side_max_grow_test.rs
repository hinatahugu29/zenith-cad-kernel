//! 円柱の側のフィレットの上限を、二分法の上の端を広げて求める（HANDOVER 4-991、
//! `ZENITH_CYL_SIDE_MAX_GROW=1`）。
//!
//! 直方体 20×30×40 の上の稜 (y=30, z=40) に沿って、軸 x・r6 の円柱で溝を抜いた差。
//! 溝と上面（z=40）の稜 y=24、溝と側面（y=30）の稜 z=34 は、平面×凹の円柱の 90° の凸の稜。
//! 半径 ρ のフィレットの中心は平面から ρ、円柱の軸から 6+ρ にあるので、平面に沿って
//! 軸から √(36+12ρ) 離れる。面の端（上面は y=0 まで 30、側面は z=0 まで 40）に届く ρ が
//! 真の上限: 上面 (30²−36)/12 = 72、側面 (40²−36)/12 = 130.333…。
//! 以前は二分法の上の端が 10r = 60 で、どちらも 59.94 と出た。

use zenith_algo::{BlendKind, BooleanEngine, BooleanOpType, BrepTransform, EdgeBlender, FaceMerger, MassCalculator, PrimitiveBuilder};
use zenith_math::{Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn groove() -> Solid {
    let tol = Tolerance::default();
    let base = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let c = PrimitiveBuilder::make_cylinder(6.0, 40.0).unwrap();
    let turn = zenith_math::Transform3::from_axis_angle(&Vec3::new(0.0, 1.0, 0.0), 90f64.to_radians());
    let c = BrepTransform::translate_solid(&BrepTransform::transform_solid(&c, &turn).unwrap(), Vec3::new(-10.0, 30.0, 40.0));
    let raw = BooleanEngine::boolean_solids_exact_result(&base, &c, BooleanOpType::Difference, &tol).unwrap().solids.remove(0);
    FaceMerger::simplify_solid(&raw, &tol).unwrap().0
}

fn volume(s: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(s, &TessellationParams { u_divisions: 64, v_divisions: 64 })
}

/// x 方向に走る長さ 20 の稜で、端の y, z が (24, 40) または (30, 34) のもの
fn groove_edges(s: &Solid) -> Vec<(u64, f64)> {
    let mut out: Vec<(u64, f64)> = Vec::new();
    for f in &s.outer_shell.faces {
        for o in &f.outer_wire.edges {
            let (a, b) = (o.edge.start_vertex.point, o.edge.end_vertex.point);
            let along_x = (a.y - b.y).abs() < 1e-6 && (a.z - b.z).abs() < 1e-6 && ((a.x - b.x).abs() - 20.0).abs() < 1e-6;
            let limit = if (a.y - 24.0).abs() < 1e-6 && (a.z - 40.0).abs() < 1e-6 {
                (900.0 - 36.0) / 12.0
            } else if (a.y - 30.0).abs() < 1e-6 && (a.z - 34.0).abs() < 1e-6 {
                (1600.0 - 36.0) / 12.0
            } else {
                continue;
            };
            if along_x && !out.iter().any(|(id, _)| *id == o.edge.id) {
                out.push((o.edge.id, limit));
            }
        }
    }
    out
}

#[test]
fn groove_edge_limits_reach_the_face_ends() {
    std::env::set_var("ZENITH_CYL_SIDE_MAX_GROW", "1");
    let s = groove();
    let edges = groove_edges(&s);
    assert_eq!(edges.len(), 2, "{edges:?}");
    let before = volume(&s);
    for (id, limit) in edges {
        let max = EdgeBlender::blendability(&s, id).unwrap().max_fillet_radius;
        eprintln!("edge {id}: 上限 {max} 閉じた式 {limit} × 0.999 = {}", limit * 0.999);
        // 控えめ（真の上限より下）で、1% 以内。`fits` は後退が面の手前で止まる所で切り、
        // さらに × 0.999 する（計測では 72 に対し 71.808、4-991）
        assert!(max < limit && max > 0.99 * limit, "limit");
        let (after, report) = EdgeBlender::blend_edge(&s, id, BlendKind::Fillet { radius: 0.95 * max }).unwrap();
        let cut = before - volume(&after);
        let rel = (cut - report.predicted_removed_volume) / report.predicted_removed_volume;
        eprintln!("  0.95 倍: 削れた {cut} 予測 {} 相対 {rel:.3e}", report.predicted_removed_volume);
        assert!(rel.abs() <= 1e-6, "removed volume");
    }
}
