//! 円柱の縁の弧の近似のフィレット（HANDOVER 4-987、`ZENITH_ARC_RIM_FILLET_APPROX=1`）。
//!
//! 帯は円環で厳密。端が軸を含まない平面に当たるとき、円環との交わりは有理でないので
//! 当てはめになり、報告の `approximation` に離れの上限が載る。端の平面が軸を含むなら
//! 交わりは子午線の四分円で厳密（`approximation` は None）。
//!
//! 削れる体積: 半径 r での削れる高さは h(r) = s − √(s² − (r − R + s)²)。
//! V = ∫_{R−s}^{R} h(r)·r·Θ(r) dr を r = R − s + s sin φ と置いてシンプソン則で（コードとは別の積み方）。

use std::f64::consts::{FRAC_PI_2, PI};

use zenith_algo::{BlendKind, BooleanEngine, BooleanOpType, BrepTransform, EdgeBlender, FaceMerger, MassCalculator, PrimitiveBuilder};
use zenith_math::{Tolerance, Vec3};
use zenith_tess::TessellationParams;
use zenith_topo::Solid;

fn volume(solid: &Solid) -> f64 {
    MassCalculator::compute_volume_from_brep(solid, &TessellationParams { u_divisions: 64, v_divisions: 64 })
}

fn removed(big: f64, s: f64, theta: &dyn Fn(f64) -> f64) -> f64 {
    let n = 20000;
    let h = FRAC_PI_2 / n as f64;
    let f = |phi: f64| {
        let r = big - s + s * phi.sin();
        s * (1.0 - phi.cos()) * r * theta(r) * s * phi.cos()
    };
    let mut sum = f(0.0) + f(FRAC_PI_2);
    for k in 1..n {
        sum += f(k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
    }
    sum * h / 3.0
}

/// D字ブロック（4-966 と同じ）: 直方体 20x30x40 と、軸 z・中心 (0,15)・r18 の円柱の積
fn d_block() -> Solid {
    let tol = Tolerance::default();
    let block = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let cylinder = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(18.0, 60.0).unwrap(), Vec3::new(0.0, 15.0, -10.0));
    let raw = BooleanEngine::boolean_solids_exact_result(&block, &cylinder, BooleanOpType::Intersection, &tol).unwrap().solids.remove(0);
    FaceMerger::simplify_solid(&raw, &tol).unwrap().0
}

/// ボス（4-979 と同じ）: 直方体の側面 x=20 に軸 z・中心 (20,15)・r6 の円柱を半分埋めた和
fn boss() -> Solid {
    let tol = Tolerance::default();
    let base = PrimitiveBuilder::make_box(20.0, 30.0, 40.0).unwrap();
    let c = BrepTransform::translate_solid(&PrimitiveBuilder::make_cylinder(6.0, 40.0).unwrap(), Vec3::new(20.0, 15.0, 0.0));
    let r = BooleanEngine::boolean_solids_exact_result(&base, &c, BooleanOpType::Union, &tol).unwrap().solids.remove(0);
    FaceMerger::simplify_solid(&r, &tol).unwrap().0
}

/// 上下の面（z=0, 40）の上の、中ほどが x > min_x の曲がった稜
fn rim_arcs(solid: &Solid, min_x: f64) -> Vec<u64> {
    let mut out = Vec::new();
    for f in &solid.outer_shell.faces {
        for w in std::iter::once(&f.outer_wire).chain(f.inner_wires.iter()) {
            for o in &w.edges {
                let (t0, t1) = o.edge.curve.param_range();
                let m = o.edge.curve.evaluate(0.5 * (t0 + t1));
                let (a, b) = (o.edge.start_vertex.point, o.edge.end_vertex.point);
                let flat = |z: f64| z.abs() < 1e-6 || (z - 40.0).abs() < 1e-6;
                let bent = ((a + (b - a) * 0.5) - m).norm() > 1e-3;
                if flat(m.z) && m.x > min_x && bent && !out.contains(&o.edge.id) {
                    out.push(o.edge.id);
                }
            }
        }
    }
    out
}

#[test]
fn fillets_a_partial_rim_approximately() {
    std::env::set_var("ZENITH_ARC_RIM_FILLET_APPROX", "1");
    let solid = d_block();
    // 上下の縁の弧（端の一方が y=0 の面にある。残りは y=30 の側の弧）
    let arcs: Vec<u64> = rim_arcs(&solid, 10.0)
        .into_iter()
        .filter(|&id| {
            solid.outer_shell.faces.iter().flat_map(|f| f.outer_wire.edges.iter()).any(|o| {
                o.edge.id == id && (o.edge.start_vertex.point.y.abs() < 1e-6 || o.edge.end_vertex.point.y.abs() < 1e-6)
            })
        })
        .collect();
    eprintln!("arcs {arcs:?}");
    let before = volume(&solid);
    for id in arcs {
        let listed = EdgeBlender::blendability(&solid, id).unwrap();
        assert!(listed.max_fillet_radius > 2.0, "{listed:?}");
        for s in [0.5, 1.0, 2.0] {
            let (after, report) = EdgeBlender::blend_edge(&solid, id, BlendKind::Fillet { radius: s }).unwrap();
            let cut = before - volume(&after);
            let want = removed(18.0, s, &|r| 2.0 * (15.0 / r).asin());
            let approx = report.approximation.expect("the end is fitted and must say so");
            eprintln!("D edge {id} s={s}: 予測 {} 実測 {cut} 独立 {want} 相対 {:.3e} 離れ {approx:.3e}", report.predicted_removed_volume, (cut - want) / want);
            assert!(approx <= 1e-6, "approximation bound");
            assert!((report.predicted_removed_volume - want).abs() <= 1e-9 * want, "prediction");
            // 円環の面は三角形の求積に回り、折れ線の p-curve の弦で面積が少しずれる
            // （ρ=2 で閉じた式 114.596119 に対し +1.2e-6）。計測では相対 9e-7 以下（4-987）
            assert!((cut - want).abs() <= 2e-6 * want, "removed volume");
        }
    }
}

#[test]
fn fillets_a_concave_ended_rim_exactly() {
    std::env::set_var("ZENITH_ARC_RIM_FILLET_APPROX", "1");
    let solid = boss();
    let arcs = rim_arcs(&solid, 20.0 + 1e-6);
    assert_eq!(arcs.len(), 4, "{arcs:?}");
    let exact_before = 24000.0 + 720.0 * PI;
    for id in arcs {
        for s in [0.5, 1.0, 2.0] {
            let (after, report) = EdgeBlender::blend_edge(&solid, id, BlendKind::Fillet { radius: s }).unwrap();
            let v = volume(&after);
            let want = removed(6.0, s, &|_| PI);
            eprintln!("boss edge {id} s={s}: 予測 {} 独立 {want} 後 {v} 差 {:.3e} 近似 {:?}", report.predicted_removed_volume, v - (exact_before - want), report.approximation);
            assert!(report.approximation.is_none(), "a meridian end is exact");
            assert!((report.predicted_removed_volume - want).abs() <= 1e-9 * want, "prediction");
            assert!((v - (exact_before - want)).abs() <= 1e-7 * want, "after volume");
        }
    }
}
