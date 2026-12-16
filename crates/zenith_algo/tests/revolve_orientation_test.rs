//! 回転で、輪郭の回りに依らず外向きの立体を返す（HANDOVER 4-998、既定オフ
//! `ZENITH_REVOLVE_ORIENT=1`）。口を切ると、一周と部分回転のどちらかで体積が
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
    std::env::var("ZENITH_REVOLVE_ORIENT").is_ok_and(|v| v == "1")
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

/// 軸をまたぐ輪郭は断る（4-999、既定オフ `ZENITH_REVOLVE_AXIS_CHECK=1`）。
#[test]
fn profile_crossing_the_axis_is_refused() {
    let tol = Tolerance::default();
    let crossing = profile(&[(-2.0, 0.0), (6.0, 0.0), (6.0, 10.0), (-2.0, 10.0)], true);
    let full = RevolveBuilder::revolve_wire_solid(&crossing, Point3::origin(), Vec3::z(), &tol);
    let part = RevolveBuilder::revolve_wire_partial_solid(&crossing, Point3::origin(), Vec3::z(), 1.0, &tol);
    let check_on = std::env::var("ZENITH_REVOLVE_AXIS_CHECK").is_ok_and(|v| v == "1");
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
