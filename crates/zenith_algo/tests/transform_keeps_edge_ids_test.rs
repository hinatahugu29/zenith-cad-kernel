//! 動かした立体でも、2 枚の面が共有する稜は 1 つの ID（元とは別の ID）（HANDOVER 4-994、
//! `ZENITH_KEEP_EDGE_IDS=1`）。口オフでは、回した直方体の角に ID が 6 つ出ていた。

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
    let on = std::env::var("ZENITH_KEEP_EDGE_IDS").ok().as_deref() == Some("1");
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
