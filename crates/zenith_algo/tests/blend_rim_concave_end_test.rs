//! 端が凹んだ角で止まる円柱の縁の弧の面取り（HANDOVER 4-981、`ZENITH_RIM_CONCAVE_END=1`）。
//!
//! 直方体（20×30×40）の側面 x=20 に、軸 z・中心 (20,15)・r6 の円柱を半分埋めた和。
//! 上下の縁の半円（継ぎ目で 2 本ずつ、計 4 本）は、両端で側面 x=20 と凹んだ角をなす。
//! 端の平面は軸を含むので、面取りは半円の全体にわたる円錐の帯で、両端は三角形の壁。
//!
//! 削れる体積: a = R − s として V = π ∫ₐᴿ (r − a) r dr = π (R³/3 − a R²/2 + a³/6)。

use std::f64::consts::PI;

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

/// 上下の縁の弧（端点の z が 0 か 40 で、端点を結ぶ線が平らでない＝曲がった稜、x > 20 を通る）
fn rim_arcs(solid: &Solid) -> Vec<u64> {
    let mut out = Vec::new();
    for f in &solid.outer_shell.faces {
        for w in std::iter::once(&f.outer_wire).chain(f.inner_wires.iter()) {
            for o in &w.edges {
                let (t0, t1) = o.edge.curve.param_range();
                let m = o.edge.curve.evaluate(0.5 * (t0 + t1));
                let flat = |z: f64| (z.abs() < 1e-6 || (z - 40.0).abs() < 1e-6);
                if flat(m.z) && m.x > 20.0 + 1e-6 && !out.contains(&o.edge.id) {
                    out.push(o.edge.id);
                }
            }
        }
    }
    out
}

fn removed(s: f64) -> f64 {
    let (r, a) = (6.0f64, 6.0 - s);
    PI * (r.powi(3) / 3.0 - a * r * r / 2.0 + a.powi(3) / 6.0)
}

#[test]
fn rim_chamfer_ends_in_triangular_walls() {
    std::env::set_var("ZENITH_RIM_CONCAVE_END", "1");
    let s = boss();
    let arcs = rim_arcs(&s);
    assert_eq!(arcs.len(), 4, "{arcs:?}");
    let exact_before = 24000.0 + 720.0 * PI;
    let params = TessellationParams { u_divisions: 64, v_divisions: 64 };
    let tess_before = MassCalculator::compute_volume_from_brep(&s, &params);
    eprintln!("before: tess {tess_before} exact {exact_before} diff {:.3e}", tess_before - exact_before);
    for id in arcs {
        for d in [0.5, 1.0, 2.0] {
            let (after, report) = EdgeBlender::blend_edge(&s, id, BlendKind::Chamfer { distance: d }).unwrap();
            let v = MassCalculator::compute_volume_from_brep(&after, &TessellationParams { u_divisions: 64, v_divisions: 64 });
            let expected = removed(d);
            let target = exact_before - expected;
            eprintln!("edge {id} d={d}: 予測 {} 閉じた式 {expected} 後 {v} 期待 {target} 相対 {:.3e}", report.predicted_removed_volume, (v - target) / expected);
            assert!((report.predicted_removed_volume - expected).abs() <= 1e-9 * expected, "prediction");
            // 削れる量によらず一定の 2e-7〜6e-7 の差が残る（実体の 3e-11 未満。4-981 の記録を参照）
            assert!((v - target).abs() <= 1e-6, "after volume");
        }
    }
}

/// 円錐の面の上下の弧の p-curve を行の上の厳密な直線にすると（4-983、`ZENITH_RIM_EXACT_ROWS=1`）、
/// 後の体積の一定の差が消え、前の体積と同じ桁（1e-9）に収まる。
#[test]
fn exact_rows_close_the_volume_gap() {
    std::env::set_var("ZENITH_RIM_CONCAVE_END", "1");
    std::env::set_var("ZENITH_RIM_EXACT_ROWS", "1");
    let s = boss();
    let exact_before = 24000.0 + 720.0 * PI;
    let params = TessellationParams { u_divisions: 64, v_divisions: 64 };
    for id in rim_arcs(&s) {
        for d in [0.5, 1.0, 2.0] {
            let (after, _) = EdgeBlender::blend_edge(&s, id, BlendKind::Chamfer { distance: d }).unwrap();
            let v = MassCalculator::compute_volume_from_brep(&after, &params);
            let target = exact_before - removed(d);
            assert!((v - target).abs() <= 1e-8, "edge {id} d={d}: {:.3e}", v - target);
        }
    }
}
