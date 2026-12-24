//! 斜めの押し出しと、輪郭の回りと逆向きの押し出し（HANDOVER 4-996、
//! 既定オン、`ZENITH_PROFILE_CAP_NORMAL=0` で切る）。蓋の平面は輪郭の平面から取る。
//! 体積の閉じた式: 輪郭の面積 × 押し出し方向の輪郭の法線への成分。
use zenith_algo::{ExtrudeBuilder, MassCalculator};
use zenith_math::{Point3, Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::{Edge, OrientedEdge, Vertex, Wire};

fn polygon(points: &[Point3]) -> Wire {
    let v: Vec<Vertex> = points.iter().copied().map(Vertex::from_point).collect();
    Wire::new(
        (0..v.len())
            .map(|i| OrientedEdge::forward(Edge::line_between(v[i].clone(), v[(i + 1) % v.len()].clone()).unwrap()))
            .collect(),
    )
}

/// 中心 0、u・v を軸に半幅 a・b の長方形（u→v の向きに回る）。
fn rect(u: Vec3, v: Vec3, a: f64, b: f64) -> Vec<Point3> {
    let o = Point3::origin();
    vec![o - u * a - v * b, o + u * a - v * b, o + u * a + v * b, o - u * a + v * b]
}

fn port_on() -> bool {
    std::env::var("ZENITH_PROFILE_CAP_NORMAL").map_or(true, |v| v != "0")
}

#[test]
fn oblique_and_backward_extrusions_have_the_prism_volume() {
    let tol = Tolerance::default();
    let params = TessellationParams::default();
    let x = Vec3::new(1.0, 0.0, 0.0);
    let y = Vec3::new(0.0, 1.0, 0.0);
    // 傾いた平面の輪郭: 法線 (1,1,1)/√3。
    let tu = Vec3::new(1.0, -1.0, 0.0).normalize();
    let tv = Vec3::new(1.0, 1.0, 1.0).normalize().cross(&tu);
    let tn = tu.cross(&tv);
    let cases: Vec<(&str, Vec<Point3>, Vec<Point3>, Vec3, Vec3)> = vec![
        ("+z", rect(x, y, 10.0, 15.0), vec![], Vec3::new(0.0, 0.0, 40.0), Vec3::z()),
        ("斜め x", rect(x, y, 10.0, 15.0), vec![], Vec3::new(5.0, 0.0, 40.0), Vec3::z()),
        ("斜め xy", rect(x, y, 10.0, 15.0), vec![], Vec3::new(5.0, 3.0, 40.0), Vec3::z()),
        ("-z", rect(x, y, 10.0, 15.0), vec![], Vec3::new(0.0, 0.0, -40.0), Vec3::z()),
        ("斜め -z", rect(x, y, 10.0, 15.0), vec![], Vec3::new(-7.0, 4.0, -25.0), Vec3::z()),
        ("穴あき 斜め", rect(x, y, 15.0, 10.0), rect(x, y, 8.0, 5.0), Vec3::new(6.0, -2.0, 25.0), Vec3::z()),
        ("穴あき -z", rect(x, y, 15.0, 10.0), rect(x, y, 8.0, 5.0), Vec3::new(0.0, 0.0, -25.0), Vec3::z()),
        ("傾いた輪郭 斜め", rect(tu, tv, 6.0, 9.0), vec![], tn * 30.0 + tu * 4.0, tn),
        ("傾いた輪郭 逆", rect(tu, tv, 6.0, 9.0), vec![], -tn * 30.0 + tv * 3.0, tn),
    ];
    let area = |p: &[Point3]| -> f64 {
        if p.is_empty() { return 0.0; }
        (p[1] - p[0]).norm() * (p[3] - p[0]).norm()
    };
    let mut worst = 0.0_f64;
    for (name, outer, hole, dir, normal) in cases {
        let holes: Vec<Wire> = if hole.is_empty() { vec![] } else { vec![polygon(&hole)] };
        let result = ExtrudeBuilder::extrude_face_with_holes(&polygon(&outer), &holes, dir, &tol);
        let expected = (area(&outer) - area(&hole)) * normal.dot(&dir).abs();
        match result {
            Ok(solid) => {
                let volume = MassCalculator::compute_volume_from_brep(&solid, &params);
                let relative = ((volume - expected) / expected).abs();
                println!("{name}: 体積 {volume:.9} 式 {expected:.9} 相対 {relative:.2e} 面 {}", solid.outer_shell.faces.len());
                worst = worst.max(relative);
            }
            Err(error) => {
                println!("{name}: 断られた {}", &error[..error.len().min(120)]);
                assert!(!port_on(), "{name}: 口を入れても断られた");
                if name == "+z" {
                    panic!("{name}: 真っ直ぐの押し出しが断られた");
                }
            }
        }
    }
    println!("最悪の相対差 {worst:.2e}");
    assert!(worst < 1e-9, "体積が式と合わない: {worst:.2e}");
}

#[test]
fn extrusion_within_the_profile_plane_is_refused() {
    if !port_on() {
        return;
    }
    let tol = Tolerance::default();
    let wire = polygon(&rect(Vec3::x(), Vec3::y(), 10.0, 15.0));
    let error = ExtrudeBuilder::extrude_wire(&wire, Vec3::new(5.0, 3.0, 0.0), &tol).unwrap_err();
    assert!(error.contains("profile plane"), "{error}");
}

/// 円の輪郭（4 分割の有理 2 次）。斜め・逆向きでも体積は πr²·h。
#[test]
fn circular_profile_oblique_and_backward() {
    let tol = Tolerance::default();
    let params = TessellationParams::default();
    let r = 7.0;
    let mut worst = 0.0_f64;
    for (name, normal, dir) in [
        ("+z", Vec3::z(), Vec3::new(0.0, 0.0, 30.0)),
        ("斜め", Vec3::z(), Vec3::new(6.0, -4.0, 30.0)),
        ("-z", Vec3::z(), Vec3::new(0.0, 0.0, -30.0)),
        ("輪郭が -z 向き、+z へ斜め", -Vec3::z(), Vec3::new(3.0, 2.0, 30.0)),
    ] {
        let wire = zenith_algo::ProfileBuilder::make_circle(r, Point3::origin(), normal, Vec3::x()).unwrap();
        let expected = std::f64::consts::PI * r * r * dir.z.abs();
        match ExtrudeBuilder::extrude_wire(&wire, dir, &tol) {
            Ok(solid) => {
                let volume = MassCalculator::compute_volume_from_brep(&solid, &params);
                let relative = ((volume - expected) / expected).abs();
                println!("円 {name}: 体積 {volume:.9} 式 {expected:.9} 相対 {relative:.2e}");
                worst = worst.max(relative);
            }
            Err(error) => {
                println!("円 {name}: 断られた {}", &error[..error.len().min(120)]);
                assert!(!port_on(), "円 {name}: 口を入れても断られた");
            }
        }
    }
    println!("円の最悪の相対差 {worst:.2e}");
    assert!(worst < 1e-6, "円の体積が式と合わない: {worst:.2e}");
}

/// 逆向きに押し出しても、輪郭の稜の ID は残る（底の蓋の稜として）。
#[test]
fn backward_extrusion_keeps_profile_edge_ids() {
    if !port_on() {
        return;
    }
    let tol = Tolerance::default();
    let wire = polygon(&rect(Vec3::x(), Vec3::y(), 10.0, 15.0));
    let ids: std::collections::BTreeSet<u64> = wire.edges.iter().map(|e| e.edge.id).collect();
    let solid = ExtrudeBuilder::extrude_wire(&wire, Vec3::new(2.0, 1.0, -30.0), &tol).unwrap();
    let found: std::collections::BTreeSet<u64> = solid
        .outer_shell
        .faces
        .iter()
        .flat_map(|f| f.outer_wire.edges.iter().map(|e| e.edge.id))
        .filter(|id| ids.contains(id))
        .collect();
    assert_eq!(found, ids, "輪郭の稜の ID が残っていない");
}
