//! 回転で、輪郭の回りに依らず外向きの立体を返す（HANDOVER 4-998、既定オン、
//! `ZENITH_REVOLVE_ORIENT=0` で切る）。口を切ると、一周と部分回転のどちらかで体積が
//! 負（面が内向き）になる。体積は管 π(R²−r²)h × 角/2π と比べる。
use zenith_algo::{MassCalculator, RevolveBuilder};
use zenith_math::{Point3, Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::{Edge, OrientedEdge, Vertex, Wire};

fn profile(points: &[(f64, f64)], plane_y: bool) -> Wire {
    let v: Vec<Vertex> = points
        .iter()
        .map(|&(r, z)| Vertex::from_point(if plane_y { Point3::new(r, 0.0, z) } else { Point3::new(0.0, r, z) }))
        .collect();
    Wire::new(
        (0..v.len())
            .map(|i| OrientedEdge::forward(Edge::line_between(v[i].clone(), v[(i + 1) % v.len()].clone()).unwrap()))
            .collect(),
    )
}

fn port_on() -> bool {
    std::env::var("ZENITH_REVOLVE_ORIENT").map_or(true, |v| v != "0")
}

#[test]
fn both_windings_give_outward_solids() {
    let tol = Tolerance::default();
    let params = TessellationParams::default();
    let ccw = [(5.0, 0.0), (8.0, 0.0), (8.0, 10.0), (5.0, 10.0)];
    let cw = [(5.0, 0.0), (5.0, 10.0), (8.0, 10.0), (8.0, 0.0)];
    let full = std::f64::consts::PI * (64.0 - 25.0) * 10.0;
    let mut negatives = 0;
    let mut worst = 0.0_f64;
    for (name, points) in [("反時計", &ccw), ("時計", &cw)] {
        for plane_y in [true, false] {
            let wire = profile(points, plane_y);
            for degrees in [30.0_f64, 90.0, 180.0, 270.0, 359.0, 360.0] {
                let solid = if degrees == 360.0 {
                    RevolveBuilder::revolve_wire_solid(&wire, Point3::origin(), Vec3::z(), &tol)
                } else {
                    RevolveBuilder::revolve_wire_partial_solid(&wire, Point3::origin(), Vec3::z(), degrees.to_radians(), &tol)
                }
                .unwrap();
                let volume = MassCalculator::compute_volume_from_brep(&solid, &params);
                let expected = full * degrees / 360.0;
                if volume < 0.0 {
                    negatives += 1;
                }
                let relative = ((volume.abs() - expected) / expected).abs();
                worst = worst.max(relative);
                println!("{name} {} {degrees}°: 体積 {volume:.6} 式 {expected:.6}", if plane_y { "xz" } else { "yz" });
            }
        }
    }
    println!("負の体積 {negatives} 件、大きさの最悪の相対差 {worst:.2e}");
    assert!(worst < 1e-9);
    if port_on() {
        assert_eq!(negatives, 0, "口を入れても裏返った立体が返った");
    } else {
        assert!(negatives > 0, "口を切った状態で裏返りが見えない（試験が働いていない）");
    }
}

/// 軸をまたぐ輪郭は断る（4-999、既定オン、`ZENITH_REVOLVE_AXIS_CHECK=0` で切る）。
#[test]
fn profile_crossing_the_axis_is_refused() {
    let tol = Tolerance::default();
    let crossing = profile(&[(-2.0, 0.0), (6.0, 0.0), (6.0, 10.0), (-2.0, 10.0)], true);
    let full = RevolveBuilder::revolve_wire_solid(&crossing, Point3::origin(), Vec3::z(), &tol);
    let part = RevolveBuilder::revolve_wire_partial_solid(&crossing, Point3::origin(), Vec3::z(), 1.0, &tol);
    let check_on = std::env::var("ZENITH_REVOLVE_AXIS_CHECK").map_or(true, |v| v != "0");
    println!("一周: {:?}", full.as_ref().err());
    println!("1 rad: {:?}", part.as_ref().err());
    if check_on {
        assert!(full.unwrap_err().contains("crosses the axis"));
        assert!(part.unwrap_err().contains("crosses the axis"));
    }
    // 軸から離れた輪郭は、口を入れても通る
    let tube = profile(&[(5.0, 0.0), (8.0, 0.0), (8.0, 10.0), (5.0, 10.0)], true);
    assert!(RevolveBuilder::revolve_wire_solid(&tube, Point3::origin(), Vec3::z(), &tol).is_ok());
}

/// 軸に触れる輪郭を回す（4-1000、既定オン、`ZENITH_REVOLVE_ON_AXIS=0` で切る）。
/// 軸の上に辺がある長方形 → 円柱、軸に頂点で触れる三角形 → 円錐、
/// 軸の上に辺がある台形 → 円錐台。体積は閉じた式 × 角/2π（大きさで比べる）。
#[test]
fn profiles_touching_the_axis() {
    let tol = Tolerance::default();
    let params = TessellationParams::default();
    let pi = std::f64::consts::PI;
    let port = std::env::var("ZENITH_REVOLVE_ON_AXIS").map_or(true, |v| v != "0");
    let shapes: Vec<(&str, Vec<(f64, f64)>, f64)> = vec![
        ("円柱", vec![(0.0, 0.0), (6.0, 0.0), (6.0, 10.0), (0.0, 10.0)], pi * 36.0 * 10.0),
        ("円柱 逆回り", vec![(0.0, 0.0), (0.0, 10.0), (6.0, 10.0), (6.0, 0.0)], pi * 36.0 * 10.0),
        ("円錐", vec![(0.0, 0.0), (6.0, 0.0), (0.0, 10.0)], pi * 36.0 * 10.0 / 3.0),
        ("円錐台", vec![(0.0, 0.0), (6.0, 0.0), (3.0, 10.0), (0.0, 10.0)], pi * 10.0 / 3.0 * (36.0 + 18.0 + 9.0)),
    ];
    let mut worst = 0.0_f64;
    let mut refused = 0;
    let mut negatives = 0;
    for (name, points, full) in &shapes {
        for plane_y in [true, false] {
            let wire = profile(points, plane_y);
            for degrees in [30.0_f64, 90.0, 180.0, 270.0, 360.0] {
                let result = if degrees == 360.0 {
                    RevolveBuilder::revolve_wire_solid(&wire, Point3::origin(), Vec3::z(), &tol)
                } else {
                    RevolveBuilder::revolve_wire_partial_solid(&wire, Point3::origin(), Vec3::z(), degrees.to_radians(), &tol)
                };
                match result {
                    Ok(solid) => {
                        let volume = MassCalculator::compute_volume_from_brep(&solid, &params);
                        let expected = full * degrees / 360.0;
                        let relative = ((volume.abs() - expected) / expected).abs();
                        worst = worst.max(relative);
                        if volume < 0.0 {
                            negatives += 1;
                        }
                        println!("{name} {degrees}°: 体積 {volume:.6} 式 {expected:.6} 相対 {relative:.2e} 面 {}", solid.outer_shell.faces.len());
                    }
                    Err(error) => {
                        refused += 1;
                        println!("{name} {degrees}°: 断られた {}", &error[..error.len().min(90)]);
                    }
                }
            }
        }
    }
    println!("断られた {refused} 件、最悪の相対差 {worst:.2e}");
    assert!(worst < 1e-9, "体積が式と合わない: {worst:.2e}");
    if port {
        assert_eq!(refused, 0, "口を入れても断られた");
        if port_on() {
            assert_eq!(negatives, 0, "4-998 と一緒に入れても裏返った立体が返った");
        }
    }
}

/// 円弧の稜が膨らんで軸をまたぐ形を、厳密に見分ける（4-999）。端点はどれも
/// 軸の手前（x = 1）にあり、左の稜だけが弦 10・矢 s の円弧で軸の側へ膨らむ。
/// 矢 s が 1 を超えると軸をまたぐ（ちょうど 1 で軸に接する）。
#[test]
fn bulging_arc_is_measured_exactly() {
    use zenith_geom::{ControlPoint3, KnotVector, NurbsCurve3};
    let check_on = std::env::var("ZENITH_REVOLVE_AXIS_CHECK").map_or(true, |v| v != "0");
    let tol = Tolerance::default();
    let make = |sagitta: f64| -> Wire {
        let p = |x: f64, z: f64| Point3::new(x, 0.0, z);
        let (a, b, c, d) = (p(1.0, 0.0), p(6.0, 0.0), p(6.0, 10.0), p(1.0, 10.0));
        let v: Vec<Vertex> = [a, b, c, d].into_iter().map(Vertex::from_point).collect();
        let half = 5.0;
        let radius = (half * half + sagitta * sagitta) / (2.0 * sagitta);
        let cos_half = (radius - sagitta) / radius;
        let center_x = 1.0 + (radius - sagitta);
        let corner = p(center_x - radius / cos_half, 5.0);
        let arc = NurbsCurve3::new(
            2,
            vec![ControlPoint3::unweighted(d), ControlPoint3::new(corner, cos_half), ControlPoint3::unweighted(a)],
            KnotVector::clamped_uniform(3, 2),
        )
        .unwrap();
        Wire::new(vec![
            OrientedEdge::forward(Edge::line_between(v[0].clone(), v[1].clone()).unwrap()),
            OrientedEdge::forward(Edge::line_between(v[1].clone(), v[2].clone()).unwrap()),
            OrientedEdge::forward(Edge::line_between(v[2].clone(), v[3].clone()).unwrap()),
            OrientedEdge::forward(Edge::new(arc, v[3].clone(), v[0].clone(), 1e-9)),
        ])
    };
    for (sagitta, crosses) in [(0.5, false), (1.0 - 1e-9, false), (1.0 + 1e-3, true), (3.0, true)] {
        let result = RevolveBuilder::revolve_wire_solid(&make(sagitta), Point3::origin(), Vec3::z(), &tol);
        let refused = result.as_ref().err().is_some_and(|e| e.contains("crosses the axis"));
        println!("矢 {sagitta}: {}", result.as_ref().err().map(|e| e.as_str()).unwrap_or("通った"));
        if check_on {
            assert_eq!(refused, crosses, "矢 {sagitta}");
        }
    }
    if check_on {
        // 1e-3 だけまたぐ形の「出た量」は厳密に 1e-3
        let error = RevolveBuilder::revolve_wire_solid(&make(1.0 + 1e-3), Point3::origin(), Vec3::z(), &tol).unwrap_err();
        assert!(error.contains("reaches 0.001000"), "{error}");
    }
}

/// 直線と円弧でない稜は、判定できないので断る（4-999。標本では測らない）。
#[test]
fn other_curves_are_refused_by_the_axis_check() {
    use zenith_geom::{ControlPoint3, KnotVector, NurbsCurve3};
    if !std::env::var("ZENITH_REVOLVE_AXIS_CHECK").map_or(true, |v| v != "0") {
        return;
    }
    let p = |x: f64, z: f64| Point3::new(x, 0.0, z);
    let (a, b, c, d) = (p(5.0, 0.0), p(8.0, 0.0), p(8.0, 10.0), p(5.0, 10.0));
    let v: Vec<Vertex> = [a, b, c, d].into_iter().map(Vertex::from_point).collect();
    // 3 次のベジエ（軸から離れた所を通る）
    let cubic = NurbsCurve3::new(
        3,
        vec![
            ControlPoint3::unweighted(d),
            ControlPoint3::unweighted(p(4.0, 7.0)),
            ControlPoint3::unweighted(p(4.0, 3.0)),
            ControlPoint3::unweighted(a),
        ],
        KnotVector::clamped_uniform(4, 3),
    )
    .unwrap();
    let wire = Wire::new(vec![
        OrientedEdge::forward(Edge::line_between(v[0].clone(), v[1].clone()).unwrap()),
        OrientedEdge::forward(Edge::line_between(v[1].clone(), v[2].clone()).unwrap()),
        OrientedEdge::forward(Edge::line_between(v[2].clone(), v[3].clone()).unwrap()),
        OrientedEdge::forward(Edge::new(cubic, v[3].clone(), v[0].clone(), 1e-9)),
    ]);
    let error = RevolveBuilder::revolve_wire_solid(&wire, Point3::origin(), Vec3::z(), &Tolerance::default()).unwrap_err();
    assert!(error.contains("only lines and circular arcs"), "{error}");
}
