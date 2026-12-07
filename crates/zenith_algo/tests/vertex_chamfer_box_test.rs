//! 頂点の面取り（HANDOVER 4-994、`ZENITH_VERTEX_CHAMFER=1`）。
//!
//! 直方体 a×b×c の角で 3 本を同じ距離 d で面取りすると、削れる体積は
//! 3 本の楔 d²(a+b+c)/2 から、2 本ずつの重なり 3·d³/3 を引き、3 本の重なり d³/4 を
//! 足し戻した d²(a+b+c)/2 − 3d³/4（包除原理）。8 つの角すべてで見る。

use zenith_algo::vertex_blend::chamfer_vertex;
use zenith_algo::{MassCalculator, PrimitiveBuilder};
use zenith_math::Point3;
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn volume(solid: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(solid, &TessellationParams { u_divisions: 16, v_divisions: 16 })
}

fn corner_edges(solid: &Solid, corner: Point3) -> Vec<u64> {
    let mut ids = Vec::new();
    for face in &solid.outer_shell.faces {
        for o in &face.outer_wire.edges {
            let e = &o.edge;
            if ((e.start_vertex.point - corner).norm() <= 1e-9 || (e.end_vertex.point - corner).norm() <= 1e-9)
                && !ids.contains(&e.id)
            {
                ids.push(e.id);
            }
        }
    }
    ids
}

#[test]
fn box_corner_chamfer_matches_inclusion_exclusion() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        eprintln!("ZENITH_VERTEX_CHAMFER=1 でだけ見る");
        return;
    }
    let (a, b, c) = (20.0, 30.0, 40.0);
    let solid = PrimitiveBuilder::make_box(a, b, c).unwrap();
    let before = volume(&solid);
    let mut corners = Vec::new();
    for face in &solid.outer_shell.faces {
        for o in &face.outer_wire.edges {
            let p = o.edge.start_vertex.point;
            if !corners.iter().any(|q: &Point3| (*q - p).norm() <= 1e-9) {
                corners.push(p);
            }
        }
    }
    assert_eq!(corners.len(), 8);
    let mut worst: f64 = 0.0;
    for corner in &corners {
        for d in [0.5, 2.0, 9.5] {
            let ids = corner_edges(&solid, *corner);
            let after = chamfer_vertex(&solid, &ids, d).unwrap_or_else(|e| panic!("corner {corner:?} d={d}: {e}"));
            let expected = d * d * (a + b + c) / 2.0 - 0.75 * d * d * d;
            let cut = before - volume(&after);
            let rel = (cut - expected).abs() / expected;
            worst = worst.max(rel);
            assert_eq!(after.outer_shell.faces.len(), 9, "corner {corner:?} d={d}");
            assert!(rel <= 1e-9, "corner {corner:?} d={d}: removed {cut}, expected {expected}, rel {rel:e}");
        }
    }
    eprintln!("worst relative error {worst:e}");
}

#[test]
fn box_corner_chamfer_refuses_past_the_shortest_edge() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        return;
    }
    let solid = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let ids = corner_edges(&solid, Point3::new(0.0, 0.0, 0.0));
    for d in [20.0, 25.0] {
        assert!(chamfer_vertex(&solid, &ids, d).is_err(), "d={d} should be refused");
    }
    assert!(chamfer_vertex(&solid, &ids[..2], 1.0).is_err());
}

#[test]
fn rotated_box_corner_chamfer_keeps_the_closed_form() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        return;
    }
    use zenith_algo::BrepTransform;
    use zenith_math::{Transform3, Vec3};
    let rot = Transform3::from_axis_angle(&Vec3::new(1.0, 2.0, 3.0).normalize(), 0.7);
    let solid = BrepTransform::transform_solid(&PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap(), &rot).unwrap();
    let corner = rot.transform_point(&Point3::new(20.0, 30.0, 40.0));
    let ids = corner_edges(&solid, corner);
    let d = 3.0;
    let after = chamfer_vertex(&solid, &ids, d).unwrap();
    let expected = d * d * 90.0 / 2.0 - 0.75 * d * d * d;
    let cut = volume(&solid) - volume(&after);
    let rel = (cut - expected).abs() / expected;
    eprintln!("rotated: removed {cut}, expected {expected}, rel {rel:e}");
    assert!(rel <= 1e-9);
}

#[test]
fn holed_box_corner_chamfer_leaves_the_bore_alone() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        return;
    }
    use zenith_algo::{BooleanEngine, BooleanOpType, BrepTransform};
    use zenith_math::{Tolerance, Vec3};
    let tol = Tolerance::default();
    let block = PrimitiveBuilder::make_box(20.0, 20.0, 20.0).unwrap();
    let drill = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(6.0, 40.0).unwrap(), Vec3::new(10.0, 10.0, -10.0));
    let holed = BooleanEngine::boolean_solids_exact_result(&block, &drill, BooleanOpType::Difference, &tol).unwrap().solids[0].clone();
    let mut worst: f64 = 0.0;
    for corner in [Point3::new(0.0, 0.0, 0.0), Point3::new(20.0, 20.0, 20.0), Point3::new(20.0, 0.0, 20.0)] {
        let ids = corner_edges(&holed, corner);
        assert_eq!(ids.len(), 3, "corner {corner:?} edges {ids:?}");
        for d in [1.0, 2.0] {
            let after = chamfer_vertex(&holed, &ids, d).unwrap_or_else(|e| panic!("corner {corner:?} d={d}: {e}"));
            let expected = d * d * 60.0 / 2.0 - 0.75 * d * d * d;
            let cut = volume(&holed) - volume(&after);
            let rel = (cut - expected).abs() / expected;
            worst = worst.max(rel);
            assert!(rel <= 1e-7, "corner {corner:?} d={d}: removed {cut}, expected {expected}, rel {rel:e}");
        }
    }
    eprintln!("holed: worst rel {worst:e}");
}

#[test]
fn all_twelve_box_edges_chamfer_at_once() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        return;
    }
    use zenith_algo::vertex_blend::chamfer_edges_by_cuts;
    let (a, b, c) = (20.0, 30.0, 40.0);
    let solid = PrimitiveBuilder::make_box(a, b, c).unwrap();
    let mut ids: Vec<u64> = Vec::new();
    for face in &solid.outer_shell.faces {
        for o in &face.outer_wire.edges {
            if !ids.contains(&o.edge.id) {
                ids.push(o.edge.id);
            }
        }
    }
    assert_eq!(ids.len(), 12);
    let mut worst: f64 = 0.0;
    for d in [0.5, 2.0, 9.0] {
        let list: Vec<(u64, f64)> = ids.iter().map(|id| (*id, d)).collect();
        let after = chamfer_edges_by_cuts(&solid, &list).unwrap_or_else(|e| panic!("d={d}: {e}"));
        // 12 本の楔 − 角ごとの重なり 3d³/4 × 8
        let expected = 2.0 * d * d * (a + b + c) - 6.0 * d * d * d;
        let cut = volume(&solid) - volume(&after);
        let rel = (cut - expected).abs() / expected;
        worst = worst.max(rel);
        assert_eq!(after.outer_shell.faces.len(), 18, "d={d}");
        assert!(rel <= 1e-9, "d={d}: removed {cut}, expected {expected}, rel {rel:e}");
    }
    eprintln!("twelve: worst rel {worst:e}");
    // 面の幅の半分（20/2）を越えると、向かい合う面取りが面を食い切る
    let list: Vec<(u64, f64)> = ids.iter().map(|id| (*id, 10.0)).collect();
    assert!(chamfer_edges_by_cuts(&solid, &list).is_err());
}

/// 斜めの三角柱（底面 (0,0),(30,0),(10,25)、押し出し (0,0,40)）。底面の角は直角でない。
/// 期待値は、半空間の共通部分の体積を別に（Python、平面 3 枚の交点と凸包の面ごとの錐）
/// 求めたもの（HANDOVER 4-992）。
fn slanted_prism() -> Solid {
    use zenith_algo::ExtrudeBuilder;
    use zenith_math::{Tolerance, Vec3};
    use zenith_topo::{Edge, OrientedEdge, Vertex, Wire};
    let v: Vec<Vertex> = [(0.0, 0.0), (30.0, 0.0), (10.0, 25.0)].iter().map(|(x, y)| Vertex::from_point(Point3::new(*x, *y, 0.0))).collect();
    let wire = Wire::new((0..3).map(|i| OrientedEdge::forward(Edge::line_between(v[i].clone(), v[(i + 1) % 3].clone()).unwrap())).collect());
    ExtrudeBuilder::extrude_wire(&wire, Vec3::new(0.0, 0.0, 40.0), &Tolerance::default()).unwrap()
}

#[test]
fn slanted_prism_corner_and_all_edges() {
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        return;
    }
    use zenith_algo::vertex_blend::chamfer_edges_by_cuts;
    let solid = slanted_prism();
    let before = volume(&solid);
    let ids = corner_edges(&solid, Point3::new(0.0, 0.0, 0.0));
    let corner = before - volume(&chamfer_vertex(&solid, &ids, 2.0).unwrap());
    let mut all: Vec<u64> = Vec::new();
    for face in &solid.outer_shell.faces {
        for o in &face.outer_wire.edges {
            if !all.contains(&o.edge.id) {
                all.push(o.edge.id);
            }
        }
    }
    let list: Vec<(u64, f64)> = all.iter().map(|id| (*id, 1.5)).collect();
    let every = before - volume(&chamfer_edges_by_cuts(&solid, &list).unwrap());
    eprintln!("slanted: before {before:.12} corner {corner:.12} all {every:.12}");
    let expected_corner: f64 = 179.229612436277;
    let expected_all: f64 = 296.872240233664;
    if expected_corner.is_finite() {
        assert!((corner - expected_corner).abs() <= 1e-9 * expected_corner);
        assert!((every - expected_all).abs() <= 1e-9 * expected_all);
    }
}

#[test]
fn edge_blender_chamfer_edges_falls_back_to_cuts_at_a_corner() {
    use zenith_algo::EdgeBlender;
    let solid = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let ids = corner_edges(&solid, Point3::new(0.0, 0.0, 0.0));
    let list: Vec<(u64, f64)> = ids.iter().map(|id| (*id, 2.0)).collect();
    let result = EdgeBlender::chamfer_edges(&solid, &list);
    if std::env::var("ZENITH_VERTEX_CHAMFER").ok().as_deref() != Some("1") {
        // 口オフでは、これまでどおり 2 本目で断られる（4-990）
        assert!(result.is_err());
        return;
    }
    let after = result.unwrap();
    let expected = 4.0 * 90.0 / 2.0 - 0.75 * 8.0;
    let rel = ((volume(&solid) - volume(&after)) - expected).abs() / expected;
    assert!(rel <= 1e-9, "rel {rel:e}");
}
