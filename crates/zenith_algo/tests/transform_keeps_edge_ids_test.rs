//! 動かした立体でも、2 枚の面が共有する稜は 1 つの ID（元とは別の ID）（HANDOVER 4-995、
//! 既定オン、`ZENITH_KEEP_EDGE_IDS=0` で切る）。口オフでは、回した直方体の角に ID が 6 つ出ていた。

use zenith_algo::{BrepTransform, EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_math::{Transform3, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn ids(solid: &Solid) -> Vec<u64> {
    let mut out = Vec::new();
    for face in &solid.outer_shell.faces {
        for o in &face.outer_wire.edges {
            if !out.contains(&o.edge.id) {
                out.push(o.edge.id);
            }
        }
    }
    out
}

fn volume(solid: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(solid, &TessellationParams { u_divisions: 16, v_divisions: 16 })
}

#[test]
fn moved_box_keeps_twelve_shared_edges_and_chamfers_alike() {
    let on = std::env::var("ZENITH_KEEP_EDGE_IDS").map_or(true, |v| v != "0");
    let solid = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let base = ids(&solid);
    assert_eq!(base.len(), 12);
    let rot = Transform3::from_axis_angle(&Vec3::new(1.0, 2.0, 3.0).normalize(), 0.7);
    let moved = [
        BrepTransform::translate_solid(&solid, Vec3::new(7.0, -3.0, 11.0)),
        BrepTransform::transform_solid(&solid, &rot).unwrap(),
    ];
    let reference = volume(&solid) - volume(&EdgeBlender::chamfer_edge(&solid, base[0], 2.0).unwrap());
    for m in &moved {
        let got = ids(m);
        if !on {
            eprintln!("口オフ: 動かしたあとの ID は {} 個", got.len());
            continue;
        }
        assert_eq!(got.len(), 12, "共有する稜は 1 つの ID");
        assert!(got.iter().all(|id| !base.contains(id)), "写しは元と別の ID（ブーリアンが取り違えない）");
        // 元の base[0] と同じ位置の稜
        let first = m.outer_shell.faces[0].outer_wire.edges[0].edge.id;
        assert_eq!(solid.outer_shell.faces[0].outer_wire.edges[0].edge.id, base[0]);
        let cut = volume(m) - volume(&EdgeBlender::chamfer_edge(m, first, 2.0).unwrap());
        let rel = (cut - reference).abs() / reference;
        eprintln!("口オン: 削れ {cut} / 動かす前 {reference}、相対 {rel:e}");
        assert!(rel <= 1e-9);
    }
}

/// 鏡像でも、共有稜は 1 つの ID（元とは別）になり、面取りが動かさない箱と同じ量を削る
/// （4-995 の追記。鏡像は各ワイヤを逆順に写す）。
#[test]
fn mirrored_box_keeps_one_id_per_shared_edge() {
    use zenith_algo::{EdgeBlender, MassCalculator, MirrorBuilder, PrimitiveBuilder};
    use zenith_math::{Point3, Tolerance, Vec3};
    let on = std::env::var("ZENITH_KEEP_EDGE_IDS").map_or(true, |v| v != "0");
    let tol = Tolerance::default();
    let params = zenith_tess::TessellationParams::default();
    let original = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let ids = |s: &zenith_topo::Solid| -> std::collections::BTreeSet<u64> {
        s.outer_shell.faces.iter().flat_map(|f| f.outer_wire.edges.iter().map(|e| e.edge.id)).collect()
    };
    let mirrored = MirrorBuilder::mirror_solid(&original, Point3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.3, 0.2), &tol).unwrap();
    println!("鏡: 稜の ID {}", ids(&mirrored).len());
    if !on {
        return;
    }
    assert_eq!(ids(&mirrored).len(), 12);
    assert!(ids(&mirrored).is_disjoint(&ids(&original)));
    let v0 = MassCalculator::compute_volume_from_brep(&mirrored, &params);
    for id in ids(&mirrored) {
        let cut = EdgeBlender::chamfer_edge(&mirrored, id, 2.0).unwrap();
        let removed = v0 - MassCalculator::compute_volume_from_brep(&cut, &params);
        // 稜の長さは 20・30・40 のどれか: 削れは 2·L
        let ok = [40.0, 60.0, 80.0].iter().any(|f| ((removed - f) / f).abs() < 1e-9);
        assert!(ok, "稜 {id}: 削れ {removed}");
    }
}

/// 配列の各複写も共有稜は 1 つの ID で、複写どうしは ID を共有しない（4-995 の追記。円形配列の 0 番目だけは元の clone）。
#[test]
fn patterned_copies_keep_their_own_shared_ids() {
    use zenith_algo::PatternBuilder;
    use zenith_math::Point3;
    let on = std::env::var("ZENITH_KEEP_EDGE_IDS").map_or(true, |v| v != "0");
    let solid = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let base = ids(&solid);
    let mut all = vec![
        PatternBuilder::linear_pattern(&solid, Vec3::new(1.0, 0.0, 0.0), 50.0, 3).unwrap(),
        PatternBuilder::circular_pattern(&solid, Point3::new(100.0, 0.0, 0.0), Vec3::new(0.3, 0.2, 1.0), 6.0, 4).unwrap(),
    ];
    // 円形配列の 0 番目は元の clone（同じ ID）。元と同じ位置なので、複写どうしだけを比べる
    let _ = &base;
    let mut seen: Vec<u64> = Vec::new();
    for copies in all.drain(..) {
        for c in &copies {
            let got = ids(c);
            if !on {
                eprintln!("口オフ: 複写の ID は {} 個", got.len());
                continue;
            }
            assert_eq!(got.len(), 12, "共有する稜は 1 つの ID");
            assert!(got.iter().all(|id| !seen.contains(id)), "複写どうしは ID を共有しない");
            seen.extend(got);
        }
    }
}
