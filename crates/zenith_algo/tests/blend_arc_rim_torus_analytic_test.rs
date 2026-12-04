//! 縁の円弧のフィレットの円環を、質量の解析の回転面の道で積む（HANDOVER 4-988、
//! `ZENITH_REV_LINE_BREAKS=1`、4-987 の口 `ZENITH_ARC_RIM_FILLET_APPROX=1` と一緒に）。
//!
//! 4-987 は円環の面を三角形の求積に回し、端の p-curve の折れ線の弦で面積が +4.5e-6 ずれ、
//! 上の縁（z=40）では原点からの腕の長さで体積の差が相対 1.28e-6 に広がった。u を子午線に
//! 取って解析の道に乗せると、上の縁（v の全範囲を走る直線の p-curve）を曲面のノットで
//! 切らないと面積が 0.2% 狂った。両方を直した状態で、上下の縁を最大の半径の 0.95 倍まで見る。
//!
//! 削れる体積は 4-987 のテストと同じ独立の積分（シンプソン）。

use std::f64::consts::FRAC_PI_2;

use zenith_algo::{BlendKind, BooleanEngine, BooleanOpType, BrepTransform, EdgeBlender, FaceMerger, MassCalculator, PrimitiveBuilder};
use zenith_math::{Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn volume(solid: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(solid, &TessellationParams { u_divisions: 64, v_divisions: 64 })
}

fn removed(s: f64) -> f64 {
    let n = 20000;
    let h = FRAC_PI_2 / n as f64;
    let f = |phi: f64| {
        let r = 18.0 - s + s * phi.sin();
        s * (1.0 - phi.cos()) * r * 2.0 * (15.0 / r).asin() * s * phi.cos()
    };
    let mut sum = f(0.0) + f(FRAC_PI_2);
    for k in 1..n {
        sum += f(k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
    }
    sum * h / 3.0
}

fn d_block() -> Solid {
    let tol = Tolerance::default();
    let block = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let cylinder = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(18.0, 60.0).unwrap(), Vec3::new(0.0, 15.0, -10.0));
    let raw = BooleanEngine::boolean_solids_exact_result(&block, &cylinder, BooleanOpType::Intersection, &tol).unwrap().solids.remove(0);
    FaceMerger::simplify_solid(&raw, &tol).unwrap().0
}

/// 上下の縁の円弧（中ほどが x > 10、曲がっていて、上下の面の上、端の一方が y=0）
fn rim_arcs(solid: &Solid) -> Vec<u64> {
    let mut out = Vec::new();
    for f in &solid.outer_shell.faces {
        for o in &f.outer_wire.edges {
            let (t0, t1) = o.edge.curve.param_range();
            let m = o.edge.curve.evaluate(0.5 * (t0 + t1));
            let (a, b) = (o.edge.start_vertex.point, o.edge.end_vertex.point);
            let flat = m.z.abs() < 1e-6 || (m.z - 40.0).abs() < 1e-6;
            let at_y0 = a.y.abs() < 1e-6 || b.y.abs() < 1e-6;
            if flat && at_y0 && m.x > 10.0 && ((a + (b - a) * 0.5) - m).norm() > 1e-3 && !out.contains(&o.edge.id) {
                out.push(o.edge.id);
            }
        }
    }
    out
}

#[test]
fn rim_fillet_volume_is_exact_up_to_the_limit() {
    std::env::set_var("ZENITH_ARC_RIM_FILLET_APPROX", "1");
    std::env::set_var("ZENITH_REV_LINE_BREAKS", "1");
    let solid = d_block();
    let arcs = rim_arcs(&solid);
    assert_eq!(arcs.len(), 2, "{arcs:?}");
    let before = volume(&solid);
    for id in arcs {
        let max = EdgeBlender::blendability(&solid, id).unwrap().max_fillet_radius;
        for s in [0.5, 2.0, 0.95 * max] {
            let (after, report) = EdgeBlender::blend_edge(&solid, id, BlendKind::Fillet { radius: s }).unwrap();
            let cut = before - volume(&after);
            let want = removed(s);
            let approx = report.approximation.expect("the end is fitted");
            eprintln!("edge {id} s={s}: 実測 {cut} 独立 {want} 相対 {:.3e} 離れ {approx:.3e}", (cut - want) / want);
            // 当てはめの止め方は 1e-6·max(s,1)（4-986）
            assert!(approx <= 1e-6 * s.max(1.0));
            assert!((report.predicted_removed_volume - want).abs() <= 1e-9 * want, "prediction");
            // 計測では ρ=0.5 の上の縁が最悪で相対 4.3e-8（端の当てはめの離れ 1.2e-7 が原点からの腕で効く。4-988）
            assert!((cut - want).abs() <= 1e-7 * want, "removed volume");
        }
    }
}
