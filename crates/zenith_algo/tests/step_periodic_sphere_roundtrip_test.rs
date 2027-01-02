//! 周期1面の球を STEP で往復させても、継ぎ目の p-curve が周期の両端に戻ること（4-1003）。
//!
//! 読み込みは p-curve を自分で作り直す。穴の無い面では継ぎ目の行きと帰りが両方 u=0 に
//! 落ち、幅0の輪が残っていた（口オフで体積が 4.49e-10 ずれる）。
//! 既定で確かめる（`ZENITH_SEAM_SPREAD_NO_HOLES=0` のときは飛ばす）。
use zenith_algo::{MassCalculator, PrimitiveBuilder};
use zenith_io::{StepExporter, StepImporter};
use zenith_tess::TessellationParams;

fn seam_ends(solid: &zenith_topo::Solid) -> Vec<(f64, f64)> {
    let face = &solid.outer_shell.faces[0];
    face.pcurves
        .as_ref()
        .unwrap()
        .outer_loop
        .segments
        .iter()
        .flat_map(|s| s.curve.control_points.iter().map(|c| (c.point.x, c.point.y)))
        .collect()
}

#[test]
fn periodic_sphere_keeps_its_seam_after_step() {
    if std::env::var("ZENITH_SEAM_SPREAD_NO_HOLES").is_ok_and(|v| v == "0") {
        return;
    }
    let params = TessellationParams::default();
    for r in [0.5, 5.0, 40.0] {
        let sphere = PrimitiveBuilder::make_sphere_periodic(r).unwrap();
        let text = StepExporter::export_solid_to_string(&sphere, "sphere");
        let back = StepImporter::import_solid_from_str(&text).unwrap();
        assert_eq!(seam_ends(&sphere), seam_ends(&back), "r={r}");
        let a = MassCalculator::compute_volume_from_brep(&sphere, &params);
        let b = MassCalculator::compute_volume_from_brep(&back, &params);
        let rel = ((a - b) / a).abs();
        assert!(rel <= 1e-12, "r={r}: rel {rel:e}");
    }
}
