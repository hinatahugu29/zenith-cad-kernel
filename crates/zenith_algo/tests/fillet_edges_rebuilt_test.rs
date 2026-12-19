//! 箱の 12 本の稜を fillet_edges で全部丸める（HANDOVER 4-1001、既定オン
//! `ZENITH_FILLET_EDGES_FOLLOW_REBUILT=0` で切る）。1 本丸めると隣の稜は切り詰められて
//! ID が変わる。4-947（既定オン）はそれを「丸め済み」として飛ばしていたので、
//! 口オフでは 12 本のうち 4 本しか丸めずに返す（面 14、削れはおよそ半分）。
//! 口オンでは、同じ直線の上に残った新しい稜を追って丸める。削れる量は角を球に
//! した丸い箱の式 abc − [A·B·C + 2r(AB+BC+CA) + πr²(A+B+C) + 4πr³/3]
//! （A = a−2r など）と比べる。
use zenith_algo::{EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_tess::TessellationParams;

fn port_on() -> bool {
    std::env::var("ZENITH_FILLET_EDGES_FOLLOW_REBUILT").map_or(true, |v| v != "0")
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

/// 四角柱（頂点が (±5,0)、(0,±5)）の上の縁 4 本だけを頼む。口オフでは 1 本を
/// 丸めずに返す（面 13）。口オンでは、4-992 の鎖が頼まれていない縦の稜まで丸める
/// ので断る（頼んでいない稜を丸めた形は、使う人から見れば誤答）。
#[test]
fn square_prism_top_rim_refuses_to_round_unasked_edges() {
    let h = 10.0_f64;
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
        let result = EdgeBlender::fillet_edges(&prism, &edges);
        if !port_on() {
            assert_eq!(result.unwrap().outer_shell.faces.len(), 13, "4-1001 の誤答（1 本を丸めずに返す）");
            continue;
        }
        let err = result.expect_err("頼んでいない縦の稜を丸めるので断る");
        eprintln!("四角柱 r={r}: {err}");
        assert!(err.contains("not asked for"), "{err}");
    }
}

/// 箱の 12 本のうち 8 本だけを頼む。口オンでは、角で 3 本目（頼んでいない稜）まで
/// 丸まるので断る。
#[test]
fn box_with_some_edges_refuses_to_round_the_rest() {
    let block = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let mut ids = Vec::new();
    for face in &block.outer_shell.faces {
        for o in &face.outer_wire.edges {
            if !ids.contains(&o.edge.id) {
                ids.push(o.edge.id);
            }
        }
    }
    let edges: Vec<(u64, f64)> = ids.iter().take(8).map(|&id| (id, 1.0)).collect();
    let result = EdgeBlender::fillet_edges(&block, &edges);
    if !port_on() {
        assert_eq!(result.unwrap().outer_shell.faces.len(), 14, "4-1001 の誤答");
        return;
    }
    let err = result.expect_err("頼んでいない稜まで丸まるので断る");
    eprintln!("箱 8 本: {err}");
    assert!(err.contains("not asked for"), "{err}");
}
