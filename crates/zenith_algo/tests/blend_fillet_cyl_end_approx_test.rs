//! 端が円柱に当たる直線の稜の、近似のフィレット（HANDOVER 4-986、`ZENITH_FILLET_CYL_END_APPROX=1`）。
//!
//! 直方体（20×30×40）の側面 x=20 に、軸 z・中心 (20,15)・r6 の円柱を半分埋めた和
//! （4-979 と同じ形）。側面の上下の稜 4 本（y 0→9、21→30）は端で円柱に当たる。
//! フィレットの円筒と円柱の交わりは有理でないので、端の曲線は当てはめになる。報告の
//! `approximation` に厳密な点からの離れの上限が載る。
//!
//! 削れる体積: 断面（直角の角から半径 ρ の四分円を除いた所）の点 (u = 20−x, w) は、
//! y=0（または 30）から円柱（y の長さ 15 − √(36 − u²)）まで。幅は g(u) = ρ − √(ρ² − (ρ−u)²)。
//! V = ∫₀^ρ g(u)(15 − √(36 − u²)) du を、u = ρ(1 − cos ψ) と置いてシンプソン則で（コードとは別の積み方）。

use std::f64::consts::{FRAC_PI_2, PI};

use zenith_algo::{BlendKind, BooleanEngine, BooleanOpType, BrepTransform, EdgeBlender, FaceMerger, MassCalculator, PrimitiveBuilder};
use zenith_math::{Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn boss() -> Solid {
    let tol = Tolerance::default();
    let base = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let c = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(6.0, 40.0).unwrap(), Vec3::new(20.0, 15.0, 0.0));
    let r = BooleanEngine::boolean_solids_exact_result(&base, &c, BooleanOpType::Union, &tol).unwrap().solids.remove(0);
    FaceMerger::simplify_solid(&r, &tol).unwrap().0
}

fn side_edges(solid: &Solid) -> Vec<u64> {
    let mut out = Vec::new();
    for f in &solid.outer_shell.faces {
        for w in std::iter::once(&f.outer_wire).chain(f.inner_wires.iter()) {
            for o in &w.edges {
                let (p, q) = (o.edge.start_vertex.point, o.edge.end_vertex.point);
                let flat = |z: f64| (z.abs() < 1e-6 || (z - 40.0).abs() < 1e-6);
                if (p.x - 20.0).abs() < 1e-6 && (q.x - 20.0).abs() < 1e-6 && flat(p.z) && (p.z - q.z).abs() < 1e-6
                    && ((p.y - q.y).abs() - 9.0).abs() < 1e-6 && !out.contains(&o.edge.id)
                {
                    out.push(o.edge.id);
                }
            }
        }
    }
    out
}

fn removed(rho: f64) -> f64 {
    let n = 20000;
    let h = FRAC_PI_2 / n as f64;
    let f = |psi: f64| {
        let u = rho * (1.0 - psi.cos());
        rho * (1.0 - psi.sin()) * (15.0 - (36.0 - u * u).sqrt()) * rho * psi.sin()
    };
    let mut sum = f(0.0) + f(FRAC_PI_2);
    for k in 1..n {
        sum += f(k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
    }
    sum * h / 3.0
}

#[test]
fn fillet_ends_on_the_cylinder_approximately() {
    std::env::set_var("ZENITH_FILLET_CYL_END_APPROX", "1");
    let s = boss();
    let edges = side_edges(&s);
    assert_eq!(edges.len(), 4);
    let exact_before = 24000.0 + 720.0 * PI;
    let params = TessellationParams { u_divisions: 64, v_divisions: 64 };
    for id in edges {
        let listed = EdgeBlender::blendability(&s, id).unwrap();
        assert!(listed.max_fillet_radius > 2.0, "{listed:?}");
        for rho in [0.5, 1.0, 2.0] {
            let (after, report) = EdgeBlender::blend_edge(&s, id, BlendKind::Fillet { radius: rho }).unwrap();
            let v = MassCalculator::compute_volume_from_brep(&after, &params);
            let expected = removed(rho);
            let target = exact_before - expected;
            let approx = report.approximation.expect("the fillet end is approximate and must say so");
            eprintln!(
                "edge {id} ρ={rho}: 予測 {} 独立 {expected} 後 {v} 期待 {target} 相対 {:.3e} 近似の離れ {approx:.3e}",
                report.predicted_removed_volume,
                (v - target) / expected
            );
            assert!(approx <= 1e-6, "approximation bound");
            assert!((report.predicted_removed_volume - expected).abs() <= 1e-9 * expected, "prediction");
            // 端の曲線と p-curve は当てはめ。計測では相対 1.6e-8 以下（4-986）
            assert!((v - target).abs() <= 5e-8 * expected, "after volume");
        }
    }
}


