//! 箱の 12 本の稜を fillet_edges で全部丸める（HANDOVER 4-1001、既定オフ
//! `ZENITH_FILLET_EDGES_FOLLOW_REBUILT=1`）。1 本丸めると隣の稜は切り詰められて
//! ID が変わる。4-947（既定オン）はそれを「丸め済み」として飛ばしていたので、
//! 口オフでは 12 本のうち 4 本しか丸めずに返す（面 14、削れはおよそ半分）。
//! 口オンでは、同じ直線の上に残った新しい稜を追って丸める。削れる量は角を球に
//! した丸い箱の式 abc − [A·B·C + 2r(AB+BC+CA) + πr²(A+B+C) + 4πr³/3]
//! （A = a−2r など）と比べる。
use zenith_algo::{EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_tess::TessellationParams;

fn port_on() -> bool {
    std::env::var("ZENITH_FILLET_EDGES_FOLLOW_REBUILT").is_ok_and(|v| v == "1")
}

#[test]
fn every_box_edge_is_rounded() {
    let params = TessellationParams::default();
    let (a, b, c) = (20.0_f64, 30.0_f64, 40.0_f64);
    let block = PrimitiveBuilder::make_box(a, b, c).unwrap();
    let v0 = MassCalculator::compute_volume_from_brep(&block, &params);
    let mut ids = Vec::new();
    for face in &block.outer_shell.faces {
        for o in &face.outer_wire.edges {
            if !ids.contains(&o.edge.id) {
                ids.push(o.edge.id);
            }
        }
    }
    assert_eq!(ids.len(), 12);
    for r in [1.0_f64, 3.0, 9.0] {
        let (aa, bb, cc) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
        let rounded = aa * bb * cc
            + 2.0 * r * (aa * bb + bb * cc + cc * aa)
            + std::f64::consts::PI * r * r * (aa + bb + cc)
            + 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
        let expect = a * b * c - rounded;
        let edges: Vec<(u64, f64)> = ids.iter().map(|&id| (id, r)).collect();
        let result = EdgeBlender::fillet_edges(&block, &edges);
        let solid = match result {
            Ok(s) => s,
            Err(err) => panic!("r={r}: 断られた {err}"),
        };
        let cut = v0 - MassCalculator::compute_volume_from_brep(&solid, &params);
        let rel = ((cut - expect) / expect).abs();
        eprintln!("r={r}: 面 {} 削れ {cut} 式 {expect} 相対 {rel:e}", solid.outer_shell.faces.len());
        if port_on() {
            assert_eq!(solid.outer_shell.faces.len(), 26, "6 + 稜 12 + 角 8");
            assert!(rel <= 1e-9);
        } else {
            // 4-1001 の誤答を記録として残す（直ったらここが落ちる）
            assert_eq!(solid.outer_shell.faces.len(), 14);
            assert!(rel > 0.3);
        }
    }
}

/// 四角柱（頂点が (±5,0)、(0,±5)）の上の縁 4 本。口オフでは 1 本を丸めずに返す
/// （面 13）。口オンでは面 18。4-992 の性質で縦の稜も同じ半径で丸まるので、
/// 体積は (h−r)(s²−(4−π)r²) + (s−2r)²r + πr²(s−2r) + 2πr³/3（s は辺の長さ）。
#[test]
fn square_prism_top_rim_is_rounded_all_round() {
    let params = TessellationParams::default();
    let (h, s) = (10.0_f64, 5.0 * 2f64.sqrt());
    let pi = std::f64::consts::PI;
    let prism = PrimitiveBuilder::make_regular_prism(4, 5.0, h).unwrap();
    let mut top = Vec::new();
    for face in &prism.outer_shell.faces {
        for o in &face.outer_wire.edges {
            let e = &o.edge;
            if (e.start_vertex.point.z - h).abs() < 1e-9 && (e.end_vertex.point.z - h).abs() < 1e-9 && !top.contains(&e.id) {
                top.push(e.id);
            }
        }
    }
    assert_eq!(top.len(), 4);
    for r in [0.5_f64, 1.0, 2.0] {
        let edges: Vec<(u64, f64)> = top.iter().map(|&id| (id, r)).collect();
        let solid = EdgeBlender::fillet_edges(&prism, &edges).unwrap();
        let faces = solid.outer_shell.faces.len();
        if !port_on() {
            assert_eq!(faces, 13, "4-1001 の誤答（1 本を丸めずに返す）");
            continue;
        }
        let expect = (h - r) * (s * s - (4.0 - pi) * r * r) + (s - 2.0 * r).powi(2) * r + pi * r * r * (s - 2.0 * r) + 2.0 * pi * r.powi(3) / 3.0;
        let v = MassCalculator::compute_volume_from_brep(&solid, &params);
        let rel = ((v - expect) / expect).abs();
        eprintln!("四角柱 r={r}: 面 {faces} 相対 {rel:e}");
        assert_eq!(faces, 18);
        assert!(rel <= 1e-9);
    }
}
