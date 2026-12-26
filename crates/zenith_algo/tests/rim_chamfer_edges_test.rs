//! 円弧 4 本の円柱の縁を chamfer_edges でまとめて面取りする（HANDOVER 4-997、
//! 既定オン、`ZENITH_CHAMFER_EDGES_SKIP_CONSUMED=0` で切る）。1 本目の面取りが縁を
//! 一周削るので、残りの 3 本は同じ幅なら飛ばす。体積は Pappus の式
//! 2π(R − d/3)·d²/2 と比べる。
use zenith_algo::{EdgeBlender, MassCalculator, PrimitiveBuilder};
use zenith_geom::Curve3;
use zenith_tess::TessellationParams;

fn port_on() -> bool {
    std::env::var("ZENITH_CHAMFER_EDGES_SKIP_CONSUMED").map_or(true, |v| v != "0")
}

fn top_rim(solid: &zenith_topo::Solid, radius: f64, height: f64) -> Vec<u64> {
    let mut ids = Vec::new();
    for face in &solid.outer_shell.faces {
        for oriented in &face.outer_wire.edges {
            let edge = &oriented.edge;
            let (a, b) = edge.curve.param_range();
            let mid = edge.curve.evaluate(0.5 * (a + b));
            let on_rim = [edge.start_vertex.point, edge.end_vertex.point, mid]
                .iter()
                .all(|p| (p.z - height).abs() < 1e-9 && ((p.x * p.x + p.y * p.y).sqrt() - radius).abs() < 1e-6);
            if on_rim && !ids.contains(&edge.id) {
                ids.push(edge.id);
            }
        }
    }
    ids
}

#[test]
fn chamfer_all_four_rim_arcs_at_once() {
    let (radius, height) = (10.0, 25.0);
    let solid = PrimitiveBuilder::make_cylinder(radius, height).unwrap();
    let rim = top_rim(&solid, radius, height);
    assert_eq!(rim.len(), 4);
    let params = TessellationParams::default();
    let v0 = MassCalculator::compute_volume_from_brep(&solid, &params);
    let mut worst = 0.0_f64;
    for d in [0.5, 1.0, 5.0, 9.9] {
        let edges: Vec<(u64, f64)> = rim.iter().map(|&id| (id, d)).collect();
        match EdgeBlender::chamfer_edges(&solid, &edges) {
            Ok(result) => {
                let removed = v0 - MassCalculator::compute_volume_from_brep(&result, &params);
                let formula = 2.0 * std::f64::consts::PI * (radius - d / 3.0) * 0.5 * d * d;
                let relative = ((removed - formula) / formula).abs();
                println!("d {d}: 取り除く {removed:.9} 式 {formula:.9} 相対 {relative:.2e}");
                worst = worst.max(relative);
            }
            Err(error) => {
                println!("d {d}: 断られた {}", &error[..error.len().min(120)]);
                assert!(!port_on(), "口を入れても断られた: {error}");
            }
        }
    }
    println!("最悪の相対差 {worst:.2e}");
    assert!(worst < 1e-9);
}

#[test]
fn different_distances_on_the_same_rim_are_refused() {
    if !port_on() {
        return;
    }
    let solid = PrimitiveBuilder::make_cylinder(10.0, 25.0).unwrap();
    let rim = top_rim(&solid, 10.0, 25.0);
    // 4 本とも頼み、1 本だけ幅を変える
    let edges = vec![(rim[0], 1.0), (rim[1], 2.0), (rim[2], 1.0), (rim[3], 1.0)];
    let error = EdgeBlender::chamfer_edges(&solid, &edges).unwrap_err();
    assert!(error.contains("already chamfered"), "{error}");
}

/// 縁の 4 本のうち 2 本だけを頼むと、1 本目の面取りが縁を一周削り、頼んでいない
/// 2 本まで削るので断る（4-1001 と同じ確かめ）。
#[test]
fn part_of_the_rim_is_refused() {
    if !port_on() {
        return;
    }
    let solid = PrimitiveBuilder::make_cylinder(10.0, 25.0).unwrap();
    let rim = top_rim(&solid, 10.0, 25.0);
    let edges = vec![(rim[0], 1.0), (rim[1], 1.0)];
    let error = EdgeBlender::chamfer_edges(&solid, &edges).unwrap_err();
    assert!(error.contains("not asked for"), "{error}");
}

/// 箱に開けた穴（凹んだ縁）でも同じ。削れる量は 2π(r + d/3)·d²/2。口オフでは断られる。
#[test]
fn hole_rim_chamfers_match_pappus() {
    use zenith_algo::{BooleanEngine, BooleanOpType, BrepTransform};
    use zenith_math::{Tolerance, Vec3};
    let pi = std::f64::consts::PI;
    let params = TessellationParams::default();
    let r = 5.0_f64;
    let block = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let tool = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(r, 60.0).unwrap(), Vec3::new(10.0, 15.0, -10.0));
    let holed = BooleanEngine::boolean_solids_exact(&block, &tool, BooleanOpType::Difference, &Tolerance::default()).unwrap();
    let v0 = MassCalculator::compute_volume_from_brep(&holed, &params);
    let mut rim = Vec::new();
    for face in &holed.outer_shell.faces {
        for o in face.outer_wire.edges.iter().chain(face.inner_wires.iter().flat_map(|w| w.edges.iter())) {
            let e = &o.edge;
            let (a, b) = e.curve.param_range();
            let mid = e.curve.evaluate(0.5 * (a + b));
            let on_rim = [e.start_vertex.point, e.end_vertex.point, mid]
                .iter()
                .all(|p| (p.z - 40.0).abs() < 1e-9 && (((p.x - 10.0).powi(2) + (p.y - 15.0).powi(2)).sqrt() - r).abs() < 1e-6);
            if on_rim && !rim.contains(&e.id) {
                rim.push(e.id);
            }
        }
    }
    assert_eq!(rim.len(), 4);
    for d in [0.5, 1.0, 2.0, 4.0] {
        let edges: Vec<(u64, f64)> = rim.iter().map(|&id| (id, d)).collect();
        let result = EdgeBlender::chamfer_edges(&holed, &edges);
        if !port_on() {
            assert!(result.is_err(), "口オフでは 2 本目で断られる");
            continue;
        }
        let cut = v0 - MassCalculator::compute_volume_from_brep(&result.unwrap(), &params);
        let expect = 2.0 * pi * (r + d / 3.0) * d * d / 2.0;
        let rel = ((cut - expect) / expect).abs();
        eprintln!("穴縁 d={d}: 相対 {rel:e}");
        assert!(rel <= 1e-9);
    }
}
