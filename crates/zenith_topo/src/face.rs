use crate::edge::{Orientation, OrientedEdge};
use crate::wire::Wire;
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU64, Ordering};
use zenith_geom::{
    ControlPoint2, CoonsPatch3, ExtremumEngine, GordonSurface3, KnotVector, NurbsCurve2,
    NurbsSurface3, PlaneSurface3, Surface3, TriangularPatch3,
};
use zenith_math::{BoundingBox3, Point2, Point3, Tolerance, Vec3};

static FACE_ID_GEN: AtomicU64 = AtomicU64::new(1);

/// 面の幾何形状表現
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FaceGeometry {
    Plane(PlaneSurface3),
    Nurbs(NurbsSurface3),
    Coons(CoonsPatch3),
    Gordon(GordonSurface3),
    Triangular(TriangularPatch3),
}

/// B-Rep フェイス（Face: 曲面 + 境界ワイヤ）
#[derive(Debug, Serialize, Deserialize)]
pub struct Face {
    pub id: u64,
    pub geometry: FaceGeometry,
    pub outer_wire: Wire,
    pub inner_wires: Vec<Wire>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pcurves: Option<FacePcurves>,
    pub orientation: Orientation,
    /// **稜が曲面からどれだけ外れているか**（4-266）。
    pub tolerance: f64,
    /// **p-curve 自身の粗さ**（4-285）。
    ///
    /// 上の `tolerance` とは**別の量**です。`tolerance` は「稜が曲面から
    /// どれだけ外れているか」、こちらは「その稜を写した p-curve が、折れ線
    /// である以上どれだけ外れるか」。**検証が見るのは2つの和**なので、
    /// 1つの数字に押し込むと必ずどちらかで落ちます（4-277、4-284）。
    ///
    /// 既定は 0。読み込みだけが実測して持たせます。
    #[serde(default)]
    pub pcurve_tolerance: f64,
    /// **一度作った p-curve を覚えておく場所**（4-274）。
    ///
    /// `pcurves()` は `&self` なので、`pcurves` が空だと**訊かれるたびに
    /// 作り直します**。実測（`linkrods.step` の和、20秒の窓）: **作り直し
    /// 4,493 回に対し、持っていたのは 666 回**。1回あたり射影を約 62 回
    /// 払うので、**その時間のほとんどが作り直しに消えていました**。
    ///
    /// **形の一部ではありません**（同じ面から必ず同じものが出ます）。
    /// なので比較にも直列化にも入れず、複製したら空から始めます。
    #[serde(skip)]
    derived_pcurves: std::sync::OnceLock<FacePcurves>,
}

impl Clone for Face {
    /// **覚えたぶんも一緒に複製します。**
    ///
    /// p-curve は面の形（曲面と境界のワイヤ）だけで決まり、それは複製で
    /// そのまま写ります。**既にある `pcurves` 欄も複製している**ので、
    /// 扱いを揃えます——片方だけ落とすと、複製のたびに作り直しに戻ります。
    ///
    /// 実測（`linkrods.step` の和、20秒の窓）: 落とすと**作り直し 5,532 回**
    /// が残りました。この経路は面をよく複製します。
    ///
    /// **複製したあとにワイヤを差し替えるなら、両方とも古くなります。**
    /// それは `pcurves` 欄に元からある前提で、ここで新しく生まれた危険では
    /// ありません。
    fn clone(&self) -> Self {
        Self {
            id: self.id,
            geometry: self.geometry.clone(),
            outer_wire: self.outer_wire.clone(),
            inner_wires: self.inner_wires.clone(),
            pcurves: self.pcurves.clone(),
            orientation: self.orientation,
            tolerance: self.tolerance,
            pcurve_tolerance: self.pcurve_tolerance,
            derived_pcurves: self.derived_pcurves.clone(),
        }
    }
}

impl PartialEq for Face {
    /// **覚えたぶんは比べません。** 形の一部ではないので、持っているか
    /// どうかで面が違うことにはなりません。
    fn eq(&self, other: &Self) -> bool {
        self.id == other.id
            && self.geometry == other.geometry
            && self.outer_wire == other.outer_wire
            && self.inner_wires == other.inner_wires
            && self.pcurves == other.pcurves
            && self.orientation == other.orientation
            && self.tolerance == other.tolerance
            && self.pcurve_tolerance == other.pcurve_tolerance
    }
}

/// Face 境界と支持曲面の検証結果
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceBoundaryValidationReport {
    pub sampled_point_count: usize,
    pub off_surface_point_count: usize,
    pub max_distance: f64,
    pub errors: Vec<String>,
}

/// Face 上の1本の3D Edgeに対応する2Dパラメータ空間曲線
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FacePcurveSegment {
    pub edge_id: u64,
    pub orientation: Orientation,
    pub curve: NurbsCurve2,
}

/// Face 上の1つのトリムループ
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FacePcurveLoop {
    pub segments: Vec<FacePcurveSegment>,
}

/// Face の外側・内側トリムをp-curveとして表したもの
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FacePcurves {
    pub outer_loop: FacePcurveLoop,
    pub inner_loops: Vec<FacePcurveLoop>,
}

/// p-curve と3D境界曲線の一致検証結果
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PcurveValidationReport {
    pub sampled_point_count: usize,
    pub mismatch_count: usize,
    pub max_distance: f64,
    pub errors: Vec<String>,
}

impl FaceBoundaryValidationReport {
    pub fn is_valid(&self) -> bool {
        self.errors.is_empty()
    }
}

impl PcurveValidationReport {
    pub fn is_valid(&self) -> bool {
        self.errors.is_empty()
    }
}

impl Face {
    pub fn new(
        geometry: FaceGeometry,
        outer_wire: Wire,
        inner_wires: Vec<Wire>,
        orientation: Orientation,
        tolerance: f64,
    ) -> Self {
        let mut face = Self {
            id: FACE_ID_GEN.fetch_add(1, Ordering::Relaxed),
            geometry,
            outer_wire,
            inner_wires,
            pcurves: None,
            orientation,
            tolerance,
            pcurve_tolerance: 0.0,
            derived_pcurves: std::sync::OnceLock::new(),
        };

        // **穴が外周の上に乗った面を、作った場所ごと捕まえる口**（4-854。
        // `ZENITH_HOLE_ON_BOUNDARY_TRACE`、既定オフ。診断専用）。
        //
        // **中点だけでは足りません**——穴の長い稜が外周に**一部だけ**
        // 重なる形を見落とすので、稜の上の7点で見ます。
        if std::env::var_os("ZENITH_HOLE_ON_BOUNDARY_TRACE").is_some()
            && !face.inner_wires.is_empty()
        {
            let slack = face.tolerance.max(1e-9) * 10.0;
            // **標本では測りません**（4-855）。長さ 20 の稜を 33 点で
            // 測ると刻みが 0.625 で、**乗っている点でも 0.3 離れて
            // 見えます**。
            let on_outer = |point: zenith_math::Point3| {
                face.outer_wire.edges.iter().any(|other| {
                    zenith_geom::ExtremumEngine::point_to_curve(
                        point,
                        &other.edge.curve,
                        32,
                        1e-12,
                    )
                    .map(|found| found.distance <= slack)
                    .unwrap_or(false)
                })
            };
            'found: for hole in &face.inner_wires {
                for oriented in &hole.edges {
                    let (t0, t1) = oriented.edge.curve.param_range();
                    if !(t1 > t0) {
                        continue;
                    }
                    let hit = (1..8).any(|k| {
                        on_outer(oriented.edge.curve.evaluate(t0 + (t1 - t0) * f64::from(k) / 8.0))
                    });
                    if hit {
                        let middle = oriented.edge.curve.evaluate((t0 + t1) * 0.5);
                        eprintln!(
                            "HOLEONBOUND 面{} 穴の稜{} の中点 ({:.4} {:.4} {:.4}) が外周の上です
{}",
                            face.id,
                            oriented.edge.id,
                            middle.x,
                            middle.y,
                            middle.z,
                            std::backtrace::Backtrace::force_capture()
                        );
                        break 'found;
                    }
                }
            }
        }

        match &face.geometry {
            FaceGeometry::Plane(_) => {
                if let Ok(pcurves) = face.derive_plane_pcurves() {
                    face.pcurves = Some(pcurves);
                }
            }
            FaceGeometry::Nurbs(_) => {
                if let Ok(pcurves) = face.derive_nurbs_boundary_pcurves(&Tolerance::default(), 8) {
                    face.pcurves = Some(pcurves);
                }
            }
            _ => {}
        }

        face
    }

    /// 穴なしのFaceを作成
    /// Whether the face covers its whole surface, with nothing trimmed away.
    ///
    /// A closed surface written as a single face - the way OpenCASCADE writes a
    /// sphere or a torus - has no real boundary. Either there is none at all,
    /// STEP's VERTEX_LOOP standing in as a single point, or what stands in for
    /// one is the seam, traversed once each way, so every edge in the loop
    /// appears twice.
    ///
    /// Such a loop encloses the whole parameter domain, but it cannot be read
    /// that way from its p-curves: a point on the seam maps to both ends of the
    /// domain at once, so the signed area it traces depends on which end the
    /// projection happens to pick. The topology says it plainly, so ask that.
    pub fn has_seam_only_boundary(&self, tol: f64) -> bool {
        if !self.inner_wires.is_empty() {
            return false;
        }
        let edges = &self.outer_wire.edges;
        if edges.is_empty() {
            return true;
        }
        edges.iter().enumerate().all(|(index, edge)| {
            edges.iter().enumerate().any(|(other_index, other)| {
                other_index != index && same_edge_geometry(edge, other, tol)
            })
        })
    }

    /// 面の軸平行バウンディングボックス (AABB) を計算
    pub fn bounding_box(&self) -> BoundingBox3 {
        let mut bbox = self.outer_wire.bounding_box();
        match &self.geometry {
            FaceGeometry::Plane(_) => {}
            FaceGeometry::Nurbs(nurbs) => {
                bbox.extend_bbox(&nurbs.bounding_box());
            }
            FaceGeometry::Coons(coons) => {
                bbox.extend_bbox(&coons.c0.bounding_box());
                bbox.extend_bbox(&coons.c1.bounding_box());
                bbox.extend_bbox(&coons.d0.bounding_box());
                bbox.extend_bbox(&coons.d1.bounding_box());
            }
            FaceGeometry::Gordon(gordon) => {
                for curve in &gordon.u_curves {
                    bbox.extend_bbox(&curve.bounding_box());
                }
                for curve in &gordon.v_curves {
                    bbox.extend_bbox(&curve.bounding_box());
                }
            }
            FaceGeometry::Triangular(tri) => {
                bbox.extend_bbox(&tri.c0.bounding_box());
                bbox.extend_bbox(&tri.c1.bounding_box());
                bbox.extend_bbox(&tri.c2.bounding_box());
            }
        }
        bbox
    }

    /// 外側境界ワイヤのみを持つ単純フェイス
    pub fn simple(geometry: FaceGeometry, outer_wire: Wire) -> Self {
        Self::new(geometry, outer_wire, Vec::new(), Orientation::Forward, 1e-6)
    }

    /// CoonsパッチからFaceを直接生成（4境界ワイヤ付き）
    pub fn from_coons_patch(coons: CoonsPatch3, wire: Wire) -> Self {
        Self::simple(FaceGeometry::Coons(coons), wire)
    }

    /// NURBS曲面からFaceを直接生成
    pub fn from_nurbs_surface(nurbs: NurbsSurface3, wire: Wire) -> Self {
        Self::simple(FaceGeometry::Nurbs(nurbs), wire)
    }

    /// Plane Face の3D境界曲線を、支持平面上の2D p-curveへ射影する。
    pub fn derive_plane_pcurves(&self) -> Result<FacePcurves, String> {
        let FaceGeometry::Plane(plane) = &self.geometry else {
            return Err("Plane p-curves can only be derived for planar faces".to_string());
        };

        let outer_loop = derive_wire_plane_pcurves(&self.outer_wire, plane)?;
        let mut inner_loops = Vec::with_capacity(self.inner_wires.len());
        for wire in &self.inner_wires {
            inner_loops.push(derive_wire_plane_pcurves(wire, plane)?);
        }

        Ok(FacePcurves {
            outer_loop,
            inner_loops,
        })
    }

    /// 保持済みp-curveがあればそれを使い、なければPlane境界から導出する。
    pub fn plane_pcurves(&self) -> Result<FacePcurves, String> {
        if let Some(pcurves) = &self.pcurves {
            return Ok(pcurves.clone());
        }

        self.derive_plane_pcurves()
    }

    /// NURBS Face の3D EdgeをUV空間のp-curveへ導出する。
    pub fn derive_nurbs_boundary_pcurves(
        &self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> Result<FacePcurves, String> {
        let FaceGeometry::Nurbs(surface) = &self.geometry else {
            return Err("NURBS p-curves can only be derived for NURBS faces".to_string());
        };

        // **受け入れる幅は、稜の外れで決めます**（4-285）。
        //
        // ここが絶対 1e-5 だと、稜が 7e-5 外れている面は p-curve を作れず、
        // **黙って共有しない経路へ落ちて**表示メッシュに穴が開きます（4-277）。
        // **p-curve の粗さは足しません**——足すと「粗いから受け入れ幅が広がり、
        // 広がったからもっと粗くなる」という輪になります（4-284 で実測）。
        let accept = tol.linear.max(self.tolerance).max(1e-6) * 10.0;
        // **場面の大きさに乗せて測れる口**（4-498。`ZENITH_PCURVE_ACCEPT_REL`。
        // **既定は無し＝いまのまま**）。
        //
        // **なぜ要るか**（4-497 の実測。尖った円錐 高さ 200 × 箱）:
        // **受け入れ幅は絶対 1e-5** なのに、**パッチの差し渡しは 200**。
        // **辿りを緩めて交線を完結させると、面から 2.15e-5 外れ**、
        // **その 2.2 倍差でここが断ります**。**締めれば辿りが終わらない**ので、
        // **間に窓がありません**（1e-8 から 1e-6 まで測ってあります）。
        //
        // **測ってから、既定に入れました**（4-498）。
        //
        // * **単独では、1 件も動きません**（`aspect_sweep_probe` の断り 6 件
        //   ——**基準と同じ**）。**広げても、いま通っている配置は通ります**
        // * **「切れたら辿り直す」と組にすると、断りが 6 → 3 件**に減ります
        //   ——**尖った円錐 高さ 200 が 3 演算とも返り、恒等式 1.4e-15**
        // * **相対の下限は 5e-7 と 7e-7 の間**（5e-7 では断り、7e-7 で通る）。
        //   **既定はその上の丸い値 1e-6** です
        //
        // **`ZENITH_PCURVE_ACCEPT_REL` で上書きできます**（**0 で止まります**）。
        // **4-284 の輪**（粗さが粗さを呼ぶ）は、**門 52 本で測ってあります**。
        let accept = match std::env::var("ZENITH_PCURVE_ACCEPT_REL")
            .ok()
            .and_then(|text| text.parse::<f64>().ok())
            .unwrap_or(1e-6)
        {
            relative if relative <= 0.0 => accept,
            relative => {
                // **差し渡しは、パラメータ領域の四隅の間でいちばん遠い距離**
                // ——`PCURVEWHY` が出している `span` と**同じ測り方**です。
                let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
                let corners = [
                    surface.evaluate(u_min, v_min),
                    surface.evaluate(u_max, v_min),
                    surface.evaluate(u_min, v_max),
                    surface.evaluate(u_max, v_max),
                ];
                let mut span = 0.0f64;
                for (index, left) in corners.iter().enumerate() {
                    for right in corners.iter().skip(index + 1) {
                        span = span.max((right - left).norm());
                    }
                }
                accept.max(span * relative)
            }
        };
        let outer_loop = derive_wire_nurbs_boundary_pcurves(
            &self.outer_wire,
            surface,
            tol,
            samples_per_edge,
            accept,
        )?;
        let mut inner_loops = Vec::with_capacity(self.inner_wires.len());
        for wire in &self.inner_wires {
            inner_loops.push(derive_wire_nurbs_boundary_pcurves(
                wire,
                surface,
                tol,
                samples_per_edge,
                accept,
            )?);
        }
        let mut outer_loop = outer_loop;
        spread_seam_only_outer_loop(&mut outer_loop, &inner_loops, surface, self.orientation, tol);
        settle_wrapping_seam_segment_by_area(&mut outer_loop, surface, self.orientation, tol);

        Ok(FacePcurves {
            outer_loop,
            inner_loops,
        })
    }

    /// 保持済みp-curveがあればそれを使い、なければFace種別に応じて導出する。
    pub fn pcurves(&self, tol: &Tolerance) -> Result<FacePcurves, String> {
        if let Some(pcurves) = &self.pcurves {
            zenith_geom::work_counter::count_pcurve_cache_hit();
            return Ok(pcurves.clone());
        }
        // **一度作ったものを覚えておきます**（4-274）。`&self` しか無いので
        // `OnceLock` を使います。**同じ面からは同じものしか出ない**ので、
        // 覚えても答えは変わりません。
        if let Some(pcurves) = self.derived_pcurves.get() {
            zenith_geom::work_counter::count_pcurve_cache_hit();
            return Ok(pcurves.clone());
        }
        zenith_geom::work_counter::count_pcurve_derivation();

        let derived = match &self.geometry {
            FaceGeometry::Plane(_) => self.derive_plane_pcurves(),
            FaceGeometry::Nurbs(_) => self.derive_nurbs_boundary_pcurves(tol, 8),
            _ => Err("p-curves are not implemented for this face geometry".to_string()),
        }?;
        // 失敗は覚えません（作れない理由が公差に依るので、次は違うかも
        // しれません）。**作れたものだけ**を置きます。
        let _ = self.derived_pcurves.set(derived.clone());
        Ok(derived)
    }

    /// Plane Face にp-curveを保持させる。
    pub fn attach_plane_pcurves(&mut self) -> Result<(), String> {
        self.pcurves = Some(self.derive_plane_pcurves()?);
        Ok(())
    }

    /// Plane Face にp-curveを保持した新しいFaceを返す。
    pub fn with_plane_pcurves(mut self) -> Result<Self, String> {
        self.attach_plane_pcurves()?;
        Ok(self)
    }

    /// NURBS Face に境界p-curveを保持させる。
    pub fn attach_nurbs_boundary_pcurves(
        &mut self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> Result<(), String> {
        self.pcurves = Some(self.derive_nurbs_boundary_pcurves(tol, samples_per_edge)?);
        Ok(())
    }

    /// NURBS Face に境界p-curveを保持した新しいFaceを返す。
    pub fn with_nurbs_boundary_pcurves(
        mut self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> Result<Self, String> {
        self.attach_nurbs_boundary_pcurves(tol, samples_per_edge)?;
        Ok(self)
    }

    /// Face 種別に応じて、p-curveが3D境界曲線と一致しているか検証する。
    pub fn validate_pcurves(
        &self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> Result<PcurveValidationReport, String> {
        let pcurves = self.pcurves(tol)?;
        // **物差しは、稜の外れと p-curve の粗さの和です**（4-285）。
        //
        // 4-266 は姉妹関数だけを面の粗さに合わせ、こちらは全体の公差のまま
        // でした。同じ面が、片方の検査では通り、もう片方で落ちます。そして
        // **和にしないと、あと 2.5% で落ちます**（4-284 の `linkrods`）。
        //
        // 自分で作った立体は両方 1e-6 と 0 なので、**ここでは何も変わりません**。
        let tol = &Tolerance {
            linear: tol.linear.max(self.tolerance + self.pcurve_tolerance),
            ..tol.clone()
        };
        let tol = &*tol;
        let mut report = PcurveValidationReport {
            sampled_point_count: 0,
            mismatch_count: 0,
            max_distance: 0.0,
            errors: Vec::new(),
        };

        validate_face_pcurve_loop(
            self,
            "outer",
            &self.outer_wire,
            &pcurves.outer_loop,
            tol,
            samples_per_edge,
            &mut report,
        );

        for (idx, (wire, pcurve_loop)) in self
            .inner_wires
            .iter()
            .zip(pcurves.inner_loops.iter())
            .enumerate()
        {
            validate_face_pcurve_loop(
                self,
                &format!("inner {idx}"),
                wire,
                pcurve_loop,
                tol,
                samples_per_edge,
                &mut report,
            );
        }

        Ok(report)
    }

    /// Plane Face のp-curveが3D境界曲線と一致しているか検証する。
    pub fn validate_plane_pcurves(
        &self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> Result<PcurveValidationReport, String> {
        let FaceGeometry::Plane(plane) = &self.geometry else {
            return Err("Plane p-curves can only be validated for planar faces".to_string());
        };

        let pcurves = self.plane_pcurves()?;
        let mut report = PcurveValidationReport {
            sampled_point_count: 0,
            mismatch_count: 0,
            max_distance: 0.0,
            errors: Vec::new(),
        };

        validate_plane_pcurve_loop(
            plane,
            "outer",
            &self.outer_wire,
            &pcurves.outer_loop,
            tol,
            samples_per_edge,
            &mut report,
        );

        for (idx, (wire, pcurve_loop)) in self
            .inner_wires
            .iter()
            .zip(pcurves.inner_loops.iter())
            .enumerate()
        {
            validate_plane_pcurve_loop(
                plane,
                &format!("inner {idx}"),
                wire,
                pcurve_loop,
                tol,
                samples_per_edge,
                &mut report,
            );
        }

        Ok(report)
    }

    /// 境界ワイヤのサンプル点が支持曲面上に乗っているか検証する。
    pub fn validate_boundary_on_surface(
        &self,
        tol: &Tolerance,
        samples_per_edge: usize,
    ) -> FaceBoundaryValidationReport {
        let mut report = FaceBoundaryValidationReport {
            sampled_point_count: 0,
            off_surface_point_count: 0,
            max_distance: 0.0,
            errors: Vec::new(),
        };

        // 直線エッジも内部点まで見る。端点だけを見ると、曲面を横切る弦が
        // 「両端が面上にある」だけで通ってしまう。
        let mut loops = vec![(
            "outer".to_string(),
            dense_loop_points(&self.outer_wire, samples_per_edge),
        )];
        for (idx, wire) in self.inner_wires.iter().enumerate() {
            loops.push((
                format!("inner {idx}"),
                dense_loop_points(wire, samples_per_edge),
            ));
        }

        for (loop_name, points) in loops {
            // **1点目だけ全域を粗く見て、あとは直前の結果を種にします**
            // （4-164）。ループが変わったら種は捨てます——別の輪の点は
            // 遠いことがあるので、悪い出発点になります。
            // **この面が、自分でどこまでと言っているか**も見ます（4-266）。
            //
            // 面は `tolerance` を持っています。ビルダーの出力は 1e-6 なので
            // 何も変わりませんが、**読んだファイルの面**は、そのファイルの
            // 粗さを持ち歩けます。実測（4-265）: OCCT が配る `linkrods.step`
            // は、位相は無傷なのに**境界が曲面から 4.145e-4 外れる**ために
            // 「立体ではない」と落ちていました。
            //
            // **全体の公差を緩めるのとは違います。** 緩めるとビルダーの出力
            // まで緩みます。ここは**その面が申告した値**を上限に使うだけです。
            // `regularize.rs` が稜で同じことをしています
            // （`tol.linear.max(edge.tolerance)`）。
            let face_allowance = tol.linear.max(self.tolerance);
            // **稜の粗さも上限に入れます**（4-550。`ZENITH_EDGE_TOL_BOUNDARY=1`。
            // **既定では走りません**）。
            //
            // **面が申告する粗さは、その面自身の話**です。**境界は隣と
            // 分け合うもの**で、**粗い隣と縫った稜は、こちらの面がいくら
            // 正確でも、隣の粗さより良くはなりません**。切り手の平面
            // （粗さ 0）に、読んだ NURBS（粗さ 1.9e-4）との交線が載ると、
            // **平面の物差しで測られて落ちます**。`regularize.rs` は稜で
            // 同じことを既にしています（`tol.linear.max(edge.tolerance)`）。
            // **4-754 で既定オンに昇格。`=0` で旧既定（面の粗さだけで
            // 見る）に戻せます。**
            let use_edge_tolerance = std::env::var("ZENITH_EDGE_TOL_BOUNDARY")
                .map(|value| value != "0")
                .unwrap_or(true);
            // **落ちた点が、どの稜のどこから来たか**を出します（4-554。
            // `ZENITH_BOUNDARY_WHY=1`）。**「稜の粗さが 1e-6 のまま」
            // までは分かっても、どの稜なのかが分からないと、上流の
            // どこで配り損ねたのかを名指しできません。**
            let name_the_edge = std::env::var_os("ZENITH_BOUNDARY_WHY").is_some();
            let mut seed: Option<Point2> = None;
            for (point, edge_tolerance, edge_span) in points {
                report.sampled_point_count += 1;
                let allowance = if use_edge_tolerance {
                    face_allowance.max(edge_tolerance)
                } else {
                    face_allowance
                };
                let (distance, landed) = self.distance_to_surface(point, seed, allowance);
                seed = landed;
                report.max_distance = report.max_distance.max(distance);
                if distance > allowance {
                    report.off_surface_point_count += 1;
                    report.errors.push(format!(
                        "Face {} boundary point on {loop_name} loop is off surface by {distance:.6e} (allowed {allowance:.6e}, edge {edge_tolerance:.6e})",
                        self.id
                    ));
                    if name_the_edge {
                        eprintln!(
                            "BOUNDARYWHY 面{} {loop_name} 点 ({:.6} {:.6} {:.6}) 外れ {distance:.6e} 許容 {allowance:.6e} 稜の粗さ {edge_tolerance:.6e} 稜の長さ {edge_span:.6e}",
                            self.id, point.x, point.y, point.z
                        );
                    }
                }
            }
        }

        report
    }

    /// 点が面からどれだけ離れているか。**着地した `(u, v)` も返します**
    /// ——次の点の種にするためです（4-164）。
    ///
    /// ## 種は、答えが良かったときだけ信じます
    ///
    /// 種を渡すと 17x17 の格子を省けますが、**遠い局所解に引きずられる**
    /// ことがあります。実測（4-164）: 輪に沿って種を渡していったら、
    /// 境界点が最大 **14.14** 離れていると報告され、45ケースの1件目で
    /// 落ちました（誤差が 1.83 → 3.75 → 5.71 …と単調に伸びる形）。
    ///
    /// **`limit` の中に収まったときだけ採ります。** 収まらなければ全域を
    /// 見直してから答えます。ここは「面の上にあるか」を判定する段なので、
    /// **収まっていない点は、どのみち全域で確かめる価値があります**。
    fn distance_to_surface(
        &self,
        point: Point3,
        seed: Option<Point2>,
        limit: f64,
    ) -> (f64, Option<Point2>) {
        let seeding_off = boundary_seeding_off();
        match &self.geometry {
            FaceGeometry::Plane(plane) => ((point - plane.origin).dot(&plane.normal).abs(), None),
            FaceGeometry::Nurbs(surface) => {
                if let Some(uv) = seed.filter(|_| !seeding_off) {
                    zenith_geom::work_counter::count_boundary_check_projection();
                    if let Ok(projection) = ExtremumEngine::point_to_surface_seeded(
                        point, surface, uv.x, uv.y, 24, 1e-9,
                    ) {
                        if projection.distance <= limit {
                            return (
                                projection.distance,
                                Some(Point2::new(projection.u, projection.v)),
                            );
                        }
                    }
                }
                zenith_geom::work_counter::count_boundary_check_projection();
                match ExtremumEngine::point_to_surface(point, surface, 24, 1e-9) {
                    Ok(projection) => (
                        projection.distance,
                        Some(Point2::new(projection.u, projection.v)),
                    ),
                    Err(_) => (f64::INFINITY, None),
                }
            }
            FaceGeometry::Coons(surface) => (sampled_surface_distance(point, surface, 16), None),
            FaceGeometry::Gordon(surface) => (sampled_surface_distance(point, surface, 16), None),
            FaceGeometry::Triangular(surface) => {
                (sampled_surface_distance(point, surface, 16), None)
            }
        }
    }
}

fn derive_wire_plane_pcurves(wire: &Wire, plane: &PlaneSurface3) -> Result<FacePcurveLoop, String> {
    let mut segments = Vec::with_capacity(wire.edges.len());

    for oriented_edge in &wire.edges {
        let mut control_points: Vec<ControlPoint2> = oriented_edge
            .edge
            .curve
            .control_points
            .iter()
            .map(|cp| ControlPoint2::new(project_to_plane_uv(cp.point, plane), cp.weight))
            .collect();
        let mut knots = oriented_edge.edge.curve.knots.clone();

        if !oriented_edge.orientation.is_forward() {
            control_points.reverse();
            knots = reverse_knot_vector(&knots, oriented_edge.edge.curve.degree);
        }

        let curve = NurbsCurve2::new(oriented_edge.edge.curve.degree, control_points, knots)?;
        segments.push(FacePcurveSegment {
            edge_id: oriented_edge.edge.id,
            orientation: oriented_edge.orientation,
            curve,
        });
    }

    Ok(FacePcurveLoop { segments })
}

fn derive_wire_nurbs_boundary_pcurves(
    wire: &Wire,
    surface: &NurbsSurface3,
    tol: &Tolerance,
    samples_per_edge: usize,
    // **稜が曲面に乗っていると認める幅**（4-285）。呼ぶ側が面の粗さから決めます。
    accept: f64,
) -> Result<FacePcurveLoop, String> {
    let mut segments = Vec::with_capacity(wire.edges.len());

    for oriented_edge in &wire.edges {
        let curve =
            match_nurbs_boundary_pcurve(oriented_edge, surface, tol, samples_per_edge, accept)?;
        segments.push(FacePcurveSegment {
            edge_id: oriented_edge.edge.id,
            orientation: oriented_edge.orientation,
            curve,
        });
    }

    settle_seam_segments(&mut segments, wire, surface, tol);

    Ok(FacePcurveLoop { segments })
}

/// 継ぎ目に丸ごと乗っている区間を、ループの隣とつながる側へ寄せる。
///
/// `settle_seam_parameters` は稜1本の中で寄せ先を決めるので、**稜が丸ごと
/// 継ぎ目に乗っている**ときは寄せ先が無く、そのまま返します。周期曲面では
/// その稜の uv は2通りあり（u=0 と u=1 が同じ3D点）、投影はどちらを返しても
/// 正しく見えます。両方が同じ側に落ちると、ループは行って戻るだけの
/// **面積0の多角形**になります。
///
/// 実測: OpenCASCADE が書いた全周の円錐と半球は、母線2本がどちらも u=0 に
/// 落ち、uv の符号付き面積がちょうど 0 になっていました。earcut は三角形を
/// 1枚も返さず、**側面がメッシュから丸ごと消えます**（底面だけの 20 三角形、
/// z 方向の広がり 0）。体積は別経路で積むので正しく、見えませんでした。
///
/// 寄せ先はループが決めます。継ぎ目に乗った区間の端は、隣の区間の端と
/// 一致していなければなりません。
fn settle_seam_segments(
    segments: &mut [FacePcurveSegment],
    wire: &Wire,
    surface: &NurbsSurface3,
    tol: &Tolerance,
) {
    if segments.len() < 2 {
        return;
    }
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    settle_seam_segment_axis(segments, wire, u_min, u_max, surface, tol, true);
    settle_seam_segment_axis(segments, wire, v_min, v_max, surface, tol, false);
}

/// **継ぎ目の判定を数えるための口**（4-411。`ZENITH_SEAM_CENSUS=1`）。
///
/// **既定の答えは変えません。** 1 度だけ読みます——この判定は面ごとに
/// 呼ばれるので、毎回読むと切り分けのために測定そのものを重くします。
fn seam_census() -> bool {
    static FLAG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *FLAG.get_or_init(|| std::env::var_os("ZENITH_SEAM_CENSUS").is_some())
}

/// **周期の端を、隣に近いほうへ寄せるのをやめる切替**（4-411。`ZENITH_NO_SEAM_ENDPICK=1`）。
///
/// **既定では寄せます。** 立てると 4-411 の前に戻り、`linkrods.step` の
/// 表示メッシュに穴が 480 本開きます。
fn seam_endpick() -> bool {
    static FLAG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *FLAG.get_or_init(|| std::env::var_os("ZENITH_NO_SEAM_ENDPICK").is_none())
}

/// **細分の段に受け入れ幅を掛け直す切替**（4-411。`ZENITH_SUBDIV_GUARD=1`）。
///
/// 立てると 4-410 の①の**前**の振る舞いに戻ります。
fn subdiv_guard() -> bool {
    static FLAG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *FLAG.get_or_init(|| std::env::var_os("ZENITH_SUBDIV_GUARD").is_some())
}

/// **細分の段で、外れた種を捨てるところを出す口**（4-411。`ZENITH_SUBDIV_WHY=1`）。
fn subdiv_why() -> bool {
    static FLAG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *FLAG.get_or_init(|| std::env::var_os("ZENITH_SUBDIV_WHY").is_some())
}

/// **`efa9c92` の `mixed` を戻すための切替**（4-411。`ZENITH_SEAM_MIXED=1`）。
///
/// **既定では使いません。** `mixed` は 4 つの門を赤にします（`foreign_slice`
/// 24 中 17 誤答、`foreign_distance` 29/3、`foreign_inertia` 24/1、
/// `grid_fallback` 15 中 9）。**円錐の底円まで「曖昧」と数えて潰す**ためです。
///
/// **無駄な行ではありません**——細分の段に受け入れ幅を掛ける（4-410 の①の
/// 前）状態では、`linkrods` の表示メッシュの穴を **34 → 0** にします。
/// **①のあとでは、どちらでも 480 本**で、何もしません（4-411 で実測）。
fn seam_mixed() -> bool {
    static FLAG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *FLAG.get_or_init(|| std::env::var_os("ZENITH_SEAM_MIXED").is_some())
}

fn settle_seam_segment_axis(
    segments: &mut [FacePcurveSegment],
    wire: &Wire,
    min: f64,
    max: f64,
    surface: &NurbsSurface3,
    tol: &Tolerance,
    along_u: bool,
) {
    let span = max - min;
    if span <= 0.0 {
        return;
    }
    // この軸が本当に周期的か。両端が同じ点に写らなければ、寄せてはいけない。
    let middle = if along_u {
        (surface.param_range().1 .0 + surface.param_range().1 .1) * 0.5
    } else {
        (surface.param_range().0 .0 + surface.param_range().0 .1) * 0.5
    };
    let (low_point, high_point) = if along_u {
        (surface.evaluate(min, middle), surface.evaluate(max, middle))
    } else {
        (surface.evaluate(middle, min), surface.evaluate(middle, max))
    };
    if (high_point - low_point).norm() > tol.linear.max(1e-9) {
        return;
    }

    let edge_of_domain = span * 1e-6;
    let coordinate = |point: &Point2| if along_u { point.x } else { point.y };

    // 曖昧なのは、**この軸の値が丸ごと片側に張り付いている**区間だけ。
    // 「各制御点が min か max のどちらかにある」では足りません。円錐の底円の
    // p-curve は u が 1 から 0 へ動く1次の直線で、制御点は 2 点ともちょうど
    // 端にあります。それを曖昧と見ると、寄せ先を決める基準が無くなります。
    // **稜そのものを見て、継ぎ目に沿って走っているかを決めます**（4-411）。
    //
    // `mixed`（どの制御点も min か max）だけでは足りませんでした——
    // **円錐の底円と、継ぎ目に沿う稜は、p-curve では見分けがつきません。**
    // どちらも「次数1・制御点2・制御=[1.0 0.0]」になります（実測で 12 本、
    // **1 本の例外もなく同じ形**でした）。
    //
    // **見分けられるのは、3D の中点を射影したとき**です。
    //
    // | | 中点を射影した軸の値 |
    // | :--- | :--- |
    // | 円錐の底円（本当に横断する） | **真ん中**（弦の中点 0.5 と一致） |
    // | 継ぎ目に沿う稜 | **端**（0 か 1。弦の中点 0.5 とは無関係） |
    //
    // `ZENITH_SUBDIV_WHY` の実測がそれです——`linkrods` は種 u=0.5 に対して
    // 真の射影が u=0.0 でした（4-411）。**u の周期は 1.0 なので 1.0 も同じ
    // 点ですが、0.0 も 1.0 も 0.5 の近くではありません。**
    //
    // **射影は、`mixed` が立った区間についてだけ払います**（実測で 12 本）。
    let rides_seam = |index: usize| -> bool {
        let Some(oriented) = wire.edges.get(index) else {
            return false;
        };
        let middle = oriented.evaluate_normalized(0.5);
        let Ok(projection) = ExtremumEngine::point_to_surface(middle, surface, 32, tol.parametric)
        else {
            return false;
        };
        let value = if along_u { projection.u } else { projection.v };
        (value - min).abs() <= edge_of_domain || (value - max).abs() <= edge_of_domain
    };

    let ambiguous: Vec<bool> = segments
        .iter()
        .enumerate()
        .map(|(index, segment)| {
            let at =
                |target: f64| {
                    segment.curve.control_points.iter().all(|control| {
                        (coordinate(&control.point) - target).abs() <= edge_of_domain
                    })
                };
            // **端に混ざって乗っている区間も曖昧です**（4-288）。
            //
            // 「全部 min」でも「全部 max」でもないが、**どの制御点も min か
            // max のどちらかに乗っている**——これは継ぎ目の上の区間が、
            // 途中で反対側へ飛んでいる形です。実測（OCCT の `linkrods.step`）:
            // 連続する境界標本が `u = 0.000000` と `u = 1.000000` になり、
            // **境界の輪が uv で自分と交わって**いました（三角形の面積が多角形の
            // 1.57 倍、重なり 12 本。4-287）。
            //
            // ここを漏らすと、寄せる相手として選ばれないので**そのまま残ります**。
            let mixed = segment.curve.control_points.iter().all(|control| {
                let value = coordinate(&control.point);
                (value - min).abs() <= edge_of_domain || (value - max).abs() <= edge_of_domain
            });
            // **数えるための口**（4-411。`ZENITH_SEAM_CENSUS=1`）。**既定の
            // 答えは変えません。** 4-410 の②は「制御点の位置だけでは、継ぎ目に
            // 張り付いた区間と、端から端へ素直に横断する区間を見分けられない」
            // で止まっています。**見分けられるかどうかは途中を見れば分かる
            // はず**ですが、**まだ数えていませんでした**。次数・制御点・
            // **途中の標本**を並べて出します。
            if seam_census() {
                let (t_min, t_max) = segment.curve.param_range();
                let inside: Vec<String> = [0.25f64, 0.5, 0.75]
                    .iter()
                    .map(|f| {
                        let t = t_min + (t_max - t_min) * f;
                        format!("{:.6}", coordinate(&segment.curve.evaluate(t)))
                    })
                    .collect();
                let controls: Vec<String> = segment
                    .curve
                    .control_points
                    .iter()
                    .map(|c| format!("{:.6}", coordinate(&c.point)))
                    .collect();
                println!(
                    "  [seam] {} 次数{} 制御点{} at_min={} at_max={} mixed={} 制御=[{}] 途中=[{}]",
                    if along_u { "u" } else { "v" },
                    segment.curve.degree,
                    segment.curve.control_points.len(),
                    at(min),
                    at(max),
                    mixed,
                    controls.join(" "),
                    inside.join(" "),
                );
            }
            // **`mixed` は既定では使いません**（4-411。`ZENITH_SEAM_MIXED=1` で戻る）。
            //
            // 4-410 の②は「戻すのは早すぎます」で止めました——**戻したら
            // `linkrods` の穴が戻るはず**、と書いただけで、**測っていません**
            // でした。測った結果は 4-411 の表のとおりです。
            at(min) || at(max) || (mixed && (seam_mixed() || rides_seam(index)))
        })
        .collect();
    if ambiguous.iter().all(|flag| *flag) || ambiguous.iter().all(|flag| !*flag) {
        return;
    }

    let count = segments.len();
    for index in 0..count {
        if !ambiguous[index] {
            continue;
        }
        // 前の区間の終わり、次の区間の始まり。曖昧でない隣だけを見る。
        let previous = (index + count - 1) % count;
        let next = (index + 1) % count;
        let mut wanted: Vec<f64> = Vec::new();
        if !ambiguous[previous] {
            let (_, t_max) = segments[previous].curve.param_range();
            wanted.push(coordinate(&segments[previous].curve.evaluate(t_max)));
        }
        if !ambiguous[next] {
            let (t_min, _) = segments[next].curve.param_range();
            wanted.push(coordinate(&segments[next].curve.evaluate(t_min)));
        }
        if wanted.is_empty() {
            continue;
        }
        let reference = wanted.iter().sum::<f64>() / wanted.len() as f64;
        let nearer = if (reference - min).abs() <= (reference - max).abs() {
            min
        } else {
            max
        };

        for control in &mut segments[index].curve.control_points {
            if along_u {
                control.point.x = nearer;
            } else {
                control.point.y = nearer;
            }
        }
    }
}

/// **継ぎ目だけでできた外周を、周期の両端へ振り分ける**（4-839）。
///
/// 周期1面の球に穴をあけると、外周は「継ぎ目を行って戻る」2区間だけに
/// なります。`settle_seam_segment_axis` は**全区間が曖昧なときは何も
/// しない**ので、2区間とも u=0 に落ちたまま、**uv で面積0・幅0の輪**が
/// 残ります。穴の無い面なら `has_seam_only_boundary` が拾いますが、
/// 穴があるとそこを通らず、テッセレーションは**外周が何も囲まない**と
/// 読んで三角形を1枚も出しません（4-837。箱∪球の球面が丸ごと消え、
/// 体積検証がずれていた根）。
///
/// 行きの区間を片方の端、帰りの区間を反対の端へ置き、**穴の輪と逆の
/// 符号**になる向きを選びます——面の向きの約束事に頼らず、同じ面の
/// 穴が決めた向きに合わせます。穴が無い面・外周が継ぎ目だけでない面・
/// 既に面積を持つ外周には触りません。
fn spread_seam_only_outer_loop(
    outer: &mut FacePcurveLoop,
    inner_loops: &[FacePcurveLoop],
    surface: &NurbsSurface3,
    orientation: Orientation,
    tol: &Tolerance,
) {
    let no_holes = inner_loops.is_empty();
    if (no_holes && !seam_spread_no_holes()) || outer.segments.len() < 2 || outer.segments.len() % 2 != 0 {
        return;
    }
    let loop_area = |segments: &[FacePcurveSegment]| -> f64 {
        let mut points: Vec<Point2> = Vec::new();
        for (index, segment) in segments.iter().enumerate() {
            let sampled = segment.curve.sample_points(16);
            points.extend(sampled.into_iter().skip(usize::from(index > 0)));
        }
        let mut area = 0.0;
        for i in 0..points.len() {
            let (a, b) = (points[i], points[(i + 1) % points.len()]);
            area += a.x * b.y - b.x * a.y;
        }
        area * 0.5
    };
    // 穴の無い面（4-1003、既定オン、`ZENITH_SEAM_SPREAD_NO_HOLES=0` で切る）は、穴の輪の
    // 代わりに「逆向きの仮の穴」を置く: 外周は表向きなら正の面積、裏向きなら負。
    let inner_sum: f64 = if no_holes {
        if orientation == Orientation::Forward { -1.0 } else { 1.0 }
    } else {
        inner_loops.iter().map(|l| loop_area(&l.segments)).sum()
    };
    if inner_sum == 0.0 {
        return;
    }
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    let domain = (u_max - u_min).abs() * (v_max - v_min).abs();
    if domain <= 0.0 || loop_area(&outer.segments).abs() > domain * 1e-6 {
        return;
    }

    for along_u in [true, false] {
        let (min, max) = if along_u { (u_min, u_max) } else { (v_min, v_max) };
        let span = max - min;
        if span <= 0.0 {
            continue;
        }
        let middle = if along_u { (v_min + v_max) * 0.5 } else { (u_min + u_max) * 0.5 };
        let (low, high) = if along_u {
            (surface.evaluate(min, middle), surface.evaluate(max, middle))
        } else {
            (surface.evaluate(middle, min), surface.evaluate(middle, max))
        };
        if (high - low).norm() > tol.linear.max(1e-9) {
            continue;
        }
        let edge_of_domain = span * 1e-6;
        let coordinate = |p: &Point2| if along_u { p.x } else { p.y };
        let other = |p: &Point2| if along_u { p.y } else { p.x };
        // どの区間も、この軸ではどちらかの端に張り付いていること。
        let pinned = outer.segments.iter().all(|segment| {
            segment.curve.control_points.iter().all(|c| {
                let value = coordinate(&c.point);
                (value - min).abs() <= edge_of_domain || (value - max).abs() <= edge_of_domain
            })
        });
        if !pinned {
            continue;
        }
        // 行き（もう一方の軸が増える）と帰りに分ける。
        let rising: Vec<bool> = outer
            .segments
            .iter()
            .map(|segment| {
                let (t0, t1) = segment.curve.param_range();
                other(&segment.curve.evaluate(t1)) > other(&segment.curve.evaluate(t0))
            })
            .collect();
        let assign = |outer: &mut FacePcurveLoop, rising_end: f64, falling_end: f64| {
            for (segment, up) in outer.segments.iter_mut().zip(&rising) {
                let target = if *up { rising_end } else { falling_end };
                for control in &mut segment.curve.control_points {
                    if along_u {
                        control.point.x = target;
                    } else {
                        control.point.y = target;
                    }
                }
            }
        };
        let original = outer.clone();
        assign(outer, max, min);
        let area = loop_area(&outer.segments);
        if area.abs() <= domain * 1e-6 {
            *outer = original;
            continue;
        }
        if area.signum() == inner_sum.signum() {
            assign(outer, min, max);
        }
        return;
    }
}

/// 穴の無い面の継ぎ目だけの外周も周期の両端へ振り分ける（4-1003、既定オフ）。
/// STEP から読み戻した周期1面の球は、外周が u=0 に落ちて幅0の輪になる。
fn seam_spread_no_holes() -> bool {
    std::env::var("ZENITH_SEAM_SPREAD_NO_HOLES").map_or(true, |v| v != "0")
}

/// **継ぎ目に乗った区間の行き先を、囲む面積で決めます**（4-847。
/// `ZENITH_SEAM_SPREAD_BY_AREA=1` で入り、既定オフ）。
///
/// 継ぎ目をまたぐ窓で周期1面を割ると、残りの片の外周には
/// **継ぎ目の区間が3本**混ざります——窓の上下の2本（窓の縁という曖昧でない
/// 隣がいるので `settle_seam_segment_axis` が u=0 に寄せます）と、
/// **反対側を丸ごと通る1本**です。最後の1本は**両隣も継ぎ目**なので
/// 寄せる相手がおらず、u=0 に残ります。すると外周は幅0の帯になり、
/// uv の符号つき面積が **−0.018989**（正しくは +0.937744）になって、
/// 片の向きも領域も壊れます（4-841 の「窓が片として出てこない」の正体）。
///
/// **隣では決まりません**（両隣とも u=0 に寄っているので、隣に合わせると
/// u=0 のまま）。決めるのは**どちらが面積を囲むか**です。片方の端へ
/// 動かして囲む面積が**2倍以上**になるなら、そちらが本当の行き先です。
fn settle_wrapping_seam_segment_by_area(
    outer: &mut FacePcurveLoop,
    surface: &NurbsSurface3,
    orientation: crate::Orientation,
    tol: &Tolerance,
) {
    if !seam_spread_by_area() || outer.segments.len() < 3 {
        return;
    }
    let loop_area = |segments: &[FacePcurveSegment]| -> f64 {
        let mut points: Vec<Point2> = Vec::new();
        for (index, segment) in segments.iter().enumerate() {
            let sampled = segment.curve.sample_points(16);
            points.extend(sampled.into_iter().skip(usize::from(index > 0)));
        }
        let mut area = 0.0;
        for i in 0..points.len() {
            let (a, b) = (points[i], points[(i + 1) % points.len()]);
            area += a.x * b.y - b.x * a.y;
        }
        area * 0.5
    };
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();

    for along_u in [true, false] {
        let (min, max) = if along_u { (u_min, u_max) } else { (v_min, v_max) };
        let span = max - min;
        if span <= 0.0 {
            continue;
        }
        // この軸で周期しているか（両端が同じ3次元の点になるか）。
        let middle = if along_u {
            (v_min + v_max) * 0.5
        } else {
            (u_min + u_max) * 0.5
        };
        let (low, high) = if along_u {
            (surface.evaluate(min, middle), surface.evaluate(max, middle))
        } else {
            (surface.evaluate(middle, min), surface.evaluate(middle, max))
        };
        if (high - low).norm() > tol.linear.max(1e-9) {
            continue;
        }
        let edge_of_domain = span * 1e-6;
        let coordinate = |point: &Point2| if along_u { point.x } else { point.y };
        // この軸の片端に丸ごと張り付いている区間だけが候補です。
        let pinned: Vec<usize> = (0..outer.segments.len())
            .filter(|index| {
                let controls = &outer.segments[*index].curve.control_points;
                controls
                    .iter()
                    .all(|c| (coordinate(&c.point) - min).abs() <= edge_of_domain)
                    || controls
                        .iter()
                        .all(|c| (coordinate(&c.point) - max).abs() <= edge_of_domain)
            })
            .collect();
        if pinned.is_empty() {
            continue;
        }
        // **決めるのは符号です**（4-847）。大きさでは決まりません——
        // 窓の片（正しくは +0.018989）も、継ぎ目の区間を反対側へ動かせば
        // **面積が 13 倍の −0.252688** になります。**向きに合う符号**を
        // 持つ方が本当の行き先で、**すでに合っているなら触りません**。
        let wanted = match orientation {
            crate::Orientation::Forward => 1.0,
            crate::Orientation::Reversed => -1.0,
        };
        let current = loop_area(&outer.segments);
        if current != 0.0 && current.signum() == wanted {
            continue;
        }
        let mut best: Option<(f64, usize, f64)> = None;
        for index in pinned {
            for target in [min, max] {
                let mut trial = outer.segments.clone();
                for control in &mut trial[index].curve.control_points {
                    if along_u {
                        control.point.x = target;
                    } else {
                        control.point.y = target;
                    }
                }
                let area = loop_area(&trial);
                if area != 0.0
                    && area.signum() == wanted
                    && area.abs() > current.abs()
                    && best.is_none_or(|(best_area, _, _)| area.abs() > best_area.abs())
                {
                    best = Some((area, index, target));
                }
            }
        }
        let Some((area, index, target)) = best else {
            continue;
        };
        if seam_spread_why() {
            println!(
                "SEAMSPREADWHY {} の区間{index} を {target} へ: 囲む面積 {current:.6} → {area:.6}",
                if along_u { "u" } else { "v" },
                index = index,
            );
        }
        for control in &mut outer.segments[index].curve.control_points {
            if along_u {
                control.point.x = target;
            } else {
                control.point.y = target;
            }
        }
        return;
    }
}

fn seam_spread_by_area() -> bool {
    std::env::var("ZENITH_SEAM_SPREAD_BY_AREA")
        .map(|value| value != "0")
        .unwrap_or(true)
}

fn seam_spread_why() -> bool {
    std::env::var_os("ZENITH_SEAM_SPREAD_WHY").is_some()
}

fn match_nurbs_boundary_pcurve(
    edge: &crate::edge::OrientedEdge,
    surface: &NurbsSurface3,
    tol: &Tolerance,
    samples_per_edge: usize,
    accept: f64,
) -> Result<NurbsCurve2, String> {
    // **どの道で作ったかを出します**（`ZENITH_PCURVE_WHY=1`。4-241）。
    //
    // 近道が2つ先に立っています。**射影の道（いちばん下）だけを直しても、
    // 近道で作られている p-curve は1つも変わりません**——実測でそれに
    // 4回連続で気づけませんでした。
    let why = std::env::var_os("ZENITH_PCURVE_WHY").is_some();
    // **稜の中点も出します**（4-252）。番号は実行ごとに変わるので、**同じ
    // 切り口かどうかは幾何で照合します**（4-247）。
    let fingerprint = || {
        // **端も添えます**（4-254）。中点だけでは、**同じ継ぎ目の全長の稜と、
        // それを割った半分の稜**が同じ指紋になります。割られているかどうかが
        // 近道の可否を分けるので、そこが見えないと切り分けられません。
        let middle = edge.evaluate_normalized(0.5);
        let start = edge.evaluate_normalized(0.0);
        let end = edge.evaluate_normalized(1.0);
        format!(
            "({:.9},{:.9},{:.9}) 長さ {:.9}",
            middle.x,
            middle.y,
            middle.z,
            (end - start).norm()
        )
    };
    // **パッチの指紋も出します**（4-254）。
    //
    // 4-253 で案1（判定の閾値）と案2（道を1本に）が潰れ、残るのは
    // 「パッチが演算ごとに張り直されるから判定が裏返る」（案3）だけです。
    // **同じ切り口が、和と積で別のパッチを見ているか**を、ここで直接
    // 突き合わせます。四隅と中心を並べれば、張り直しの差は出ます。
    let patch_fingerprint = || {
        let ((u_lo, u_hi), (v_lo, v_hi)) = surface.param_range();
        let corner = |u: f64, v: f64| {
            let p = surface.evaluate(u, v);
            format!("{:.9},{:.9},{:.9}", p.x, p.y, p.z)
        };
        format!(
            "[{} | {} | {} | {} | {}]",
            corner(u_lo, v_lo),
            corner(u_hi, v_lo),
            corner(u_lo, v_hi),
            corner(u_hi, v_hi),
            corner((u_lo + u_hi) * 0.5, (v_lo + v_hi) * 0.5)
        )
    };
    // **近道を止める口**（`ZENITH_NO_PCURVE_SHORTCUT=1`。4-253）。
    //
    // H6 の原因は「同じ切り口が、和と積で別の道を通る」ことでした（4-252）。
    // **道を1本に決めれば直るのか**を、実装を入れる前に測るための口です。
    // **答えが変わります**——速くするために外す口ではありません。
    let no_shortcut = std::env::var_os("ZENITH_NO_PCURVE_SHORTCUT").is_some();
    if !no_shortcut {
        if let Ok(curve) = match_nurbs_outer_boundary_pcurve(edge, surface, tol, samples_per_edge) {
            if why {
                eprintln!(
                    "PCURVEPATH {} : パッチの縁に合わせた : {}",
                    fingerprint(),
                    patch_fingerprint()
                );
            }
            return Ok(curve);
        }
    }

    if let Ok(curve) = match_affine_patch_pcurve(edge, surface, tol) {
        if why {
            eprintln!(
                "PCURVEPATH {} : アフィンなパッチ : {}",
                fingerprint(),
                patch_fingerprint()
            );
        }
        return Ok(curve);
    }

    if why {
        eprintln!(
            "PCURVEPATH {} : 射影して当てはめた : {}",
            fingerprint(),
            patch_fingerprint()
        );
    }
    project_edge_to_nurbs_pcurve(edge, surface, tol, samples_per_edge, accept)
}

/// A surface whose parameters map to space by an affine transform.
///
/// Converting a solid to B-splines turns every planar face into a patch like
/// this: degree one each way, four corners, no weights. The parameters are then
/// just coordinates in the plane, and there is nothing to approximate.
struct AffinePatch {
    origin: Point3,
    du: Vec3,
    dv: Vec3,
    u_min: f64,
    v_min: f64,
}

impl AffinePatch {
    /// The parameters naming `point`, or `None` when it is off the plane.
    fn parameters_of(&self, point: Point3, limit: f64) -> Option<Point2> {
        let relative = point - self.origin;
        let uu = self.du.dot(&self.du);
        let uv = self.du.dot(&self.dv);
        let vv = self.dv.dot(&self.dv);
        let ru = relative.dot(&self.du);
        let rv = relative.dot(&self.dv);

        let det = uu * vv - uv * uv;
        if det.abs() <= 1e-15 {
            return None;
        }
        let along_u = (ru * vv - rv * uv) / det;
        let along_v = (rv * uu - ru * uv) / det;

        // 面内に無い点は写せない。有理曲線の制御点は曲面上には無いが、
        // 平面の上には乗っているので、これで弾かれない。
        if (relative - self.du * along_u - self.dv * along_v).norm() > limit {
            return None;
        }

        Some(Point2::new(self.u_min + along_u, self.v_min + along_v))
    }
}

/// Reads a surface's affine map, and checks that it really follows one.
fn affine_patch(surface: &NurbsSurface3, tol: &Tolerance) -> Option<AffinePatch> {
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    let u_span = u_max - u_min;
    let v_span = v_max - v_min;
    if !(u_span > 0.0 && v_span > 0.0) {
        return None;
    }

    let origin = surface.evaluate(u_min, v_min);
    let du = (surface.evaluate(u_max, v_min) - origin) / u_span;
    let dv = (surface.evaluate(u_min, v_max) - origin) / v_span;

    // 三隅から取った写像が本当に曲面と一致するか、格子で確かめる。
    // 一致しなければアフィンではないので、近似の経路に任せる。
    let extent = du.norm().max(dv.norm()).max(1.0) * u_span.max(v_span);
    let limit = tol.linear.max(1e-9) * extent.max(1.0);
    for i in 0..=4 {
        for j in 0..=4 {
            let u = u_min + u_span * i as f64 / 4.0;
            let v = v_min + v_span * j as f64 / 4.0;
            let expected = origin + du * (u - u_min) + dv * (v - v_min);
            if (surface.evaluate(u, v) - expected).norm() > limit {
                return None;
            }
        }
    }

    Some(AffinePatch {
        origin,
        du,
        dv,
        u_min,
        v_min,
    })
}

/// The exact p-curve of an edge on a surface whose parameters are affine.
///
/// An affine map carries a NURBS curve to a NURBS curve of the same degree,
/// knots and weights, so the p-curve is the edge's own control points put
/// through the map. Nothing is sampled and nothing is approximated, which is
/// what the polyline path could not manage: a circle on such a patch came
/// through as an octagon, 0.889 off its own edge and a tenth short on area.
fn match_affine_patch_pcurve(
    edge: &crate::edge::OrientedEdge,
    surface: &NurbsSurface3,
    tol: &Tolerance,
) -> Result<NurbsCurve2, String> {
    let patch = affine_patch(surface, tol)
        .ok_or_else(|| "Surface parameters are not affine".to_string())?;

    let scale = edge
        .edge
        .curve
        .control_points
        .iter()
        .fold(0.0f64, |worst, cp| {
            worst.max((cp.point - patch.origin).norm())
        })
        .max(1.0);
    let limit = tol.linear.max(1e-9) * scale;

    let mut control_points: Vec<ControlPoint2> =
        Vec::with_capacity(edge.edge.curve.control_points.len());
    for cp in &edge.edge.curve.control_points {
        let uv = patch
            .parameters_of(cp.point, limit)
            .ok_or_else(|| format!("Edge {} leaves the plane of the patch", edge.edge.id))?;
        control_points.push(ControlPoint2::new(uv, cp.weight));
    }

    let mut knots = edge.edge.curve.knots.clone();
    if !edge.orientation.is_forward() {
        control_points.reverse();
        knots = reverse_knot_vector(&knots, edge.edge.curve.degree);
    }

    let curve = NurbsCurve2::new(edge.edge.curve.degree, control_points, knots)?;

    // 主張で終わらせない。出来た p-curve を曲面に戻して、辺と一致するか測る。
    let (t_min, t_max) = curve.param_range();
    for step in 0..=16 {
        let fraction = step as f64 / 16.0;
        let uv = curve.evaluate(t_min + (t_max - t_min) * fraction);
        let from_surface = surface.evaluate(uv.x, uv.y);
        let from_edge = edge.evaluate_normalized(fraction);
        if (from_surface - from_edge).norm() > limit {
            return Err(format!(
                "Edge {} affine p-curve differs from the edge",
                edge.edge.id
            ));
        }
    }

    Ok(curve)
}

fn match_nurbs_outer_boundary_pcurve(
    edge: &crate::edge::OrientedEdge,
    surface: &NurbsSurface3,
    tol: &Tolerance,
    samples_per_edge: usize,
) -> Result<NurbsCurve2, String> {
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    let candidates = [
        (Point2::new(u_min, v_min), Point2::new(u_max, v_min)),
        (Point2::new(u_max, v_min), Point2::new(u_min, v_min)),
        (Point2::new(u_max, v_max), Point2::new(u_min, v_max)),
        (Point2::new(u_min, v_max), Point2::new(u_max, v_max)),
        (Point2::new(u_min, v_max), Point2::new(u_min, v_min)),
        (Point2::new(u_min, v_min), Point2::new(u_min, v_max)),
        (Point2::new(u_max, v_min), Point2::new(u_max, v_max)),
        (Point2::new(u_max, v_max), Point2::new(u_max, v_min)),
    ];

    // 候補は「パラメータ空間の直線」なので、辺のパラメータ付けがその直線に
    // アフィンに乗っているときしか正しくない。ここは構成と同じ分割数で
    // 測っているので、乗っていない辺が節点だけで一致して通る余地がある。
    // その場合でも 37 点で測り直す `validate_pcurves` が落とすため、誤答には
    // ならない（明示的なエラーになる）。実際にそれで落ちる検体はまだ
    // 見つかっていないので、直す根拠が測れるまで触らない。
    let samples = samples_per_edge.max(2);
    let mut best: Option<(f64, Point2, Point2)> = None;

    for (uv0, uv1) in candidates {
        let mut max_distance: f64 = 0.0;
        for i in 0..=samples {
            let t = i as f64 / samples as f64;
            let uv = uv0 + (uv1 - uv0) * t;
            let surface_point = surface.evaluate(uv.x, uv.y);
            let edge_point = edge.evaluate_normalized(t);
            max_distance = max_distance.max((surface_point - edge_point).norm());
        }

        if best
            .as_ref()
            .map(|(best_distance, _, _)| max_distance < *best_distance)
            .unwrap_or(true)
        {
            best = Some((max_distance, uv0, uv1));
        }
    }

    let Some((distance, uv0, uv1)) = best else {
        return Err("No NURBS boundary candidate was evaluated".to_string());
    };

    if distance > tol.linear.max(1e-6) * 10.0 {
        return Err(format!(
            "Edge {} is not on a NURBS iso-boundary; max distance {distance:.6e}",
            edge.edge.id
        ));
    }

    // **受け入れた距離を出します**（`ZENITH_PCURVE_WHY=1`。4-253）。
    //
    // 判定は**絶対 1e-5**です。本当にパッチの縁に乗る稜は距離がほぼ 0 の
    // はずなので、**分布が二山なら、閾値を下げても縁の稜は落ちません**。
    // H6 は「同じ切り口が演算ごとに違う道を通る」ことが原因なので
    // （4-252）、**裏返る余地がどれくらいあるか**をここで測ります。
    if std::env::var_os("ZENITH_PCURVE_WHY").is_some() {
        // パッチの大きさも添えます。絶対の閾値が模型に対してどれくらいかは、
        // これがないと分かりません。
        let ((a, b), (c, d)) = surface.param_range();
        let span = (surface.evaluate(a, c) - surface.evaluate(b, d)).norm();
        eprintln!("PCURVEEDGE 受け入れた距離 {distance:.6e}  パッチの差し渡し {span:.6e}");
    }

    NurbsCurve2::bspline_from_points(1, vec![uv0, uv1])
}

/// Projects a 3D edge onto a NURBS surface as a polyline in parameter space.
///
/// Two things decide whether this is any good, and only one of them used to be
/// checked. Even spacing confirmed that the sampled points sat on the surface,
/// and never that the straight run between two of them followed the edge: a
/// circle came through as an octagon, every corner exactly on the surface and
/// the trimmed region a tenth too small. So the samples are placed where the
/// curve needs them, judged by how far the chord strays from the edge, which is
/// the same quantity validation measures.
///
/// The knots are the edge parameters the samples were taken at, so a given
/// fraction along the p-curve is the same fraction along the edge. Spacing the
/// knots evenly while spacing the samples unevenly breaks that correspondence,
/// and the p-curve then reads as wrong even where it is right.
fn project_edge_to_nurbs_pcurve(
    edge: &crate::edge::OrientedEdge,
    surface: &NurbsSurface3,
    tol: &Tolerance,
    samples_per_edge: usize,
    accept: f64,
) -> Result<NurbsCurve2, String> {
    // **受け入れる幅は呼ぶ側が決めます**（4-285）。細かさは `tol` のまま。
    let on_surface_limit = accept;
    // **閉包の外からも読めるようにします**（4-273）。割るのをやめる判断に要ります。
    let max_distance = std::cell::Cell::new(0.0f64);

    // **種を渡した答えは、面の上に乗っていたときだけ信じます**（4-164）。
    //
    // 種を渡すと 17x17 の格子と8段の詰め（曲面評価 353 回）を省けますが、
    // **継ぎ目のそばでは別の枝へ引きずられます**。実測: 種を無条件に
    // 信じると `contact_placement_probe` が **81 ok → 75 ok**（6演算が
    // 断られる）になりました。**テストは全部通っていました。**
    //
    // 辺は面の上にあるはずなので、`on_surface_limit` を超えた答えは
    // 採りません。超えたら全域を見直します——**そこは元の値段に戻るだけ**
    // で、悪くはなりません。
    let seeding_off = pcurve_seeding_off();
    // **`guarded` は「種の答えを、面に乗っていたときだけ採る」**という意味です
    // （4-410）。
    //
    // **細分の段では、これを掛けてはいけません。** 4-164 が種渡しを入れた
    // とき、**細分の段は前から種を無条件に使っていました**——そこへ受け入れ
    // 幅を掛けたことで、**外れた点だけが全域の射影へ落ちる**ようになり、
    // **同じ 1 本の p-curve の中で 2 つの経路が混ざり**ました。
    //
    // 実測（`pipe_bend`。曲がった管の壁 1 枚）:
    //
    // | | 面0 の符号つき体積 | `compute_from_brep` |
    // | :--- | ---: | ---: |
    // | 種を一切使わない | 1241.863822 | **335.103216** |
    // | 細分だけ無条件（親と同じ） | 1241.863822 | **1579.136704** |
    //
    // **正しい答えを出すのは、種を使ったほう**です。全域の射影は、継ぎ目の
    // ある管では別の枝を選びます。
    // **周期の端は、隣に近いほうを選びます**（4-411。`ZENITH_SEAM_ENDPICK=1`）。
    //
    // **`u = 0` と `u = 1` は同じ点**なので、射影はどちらを返しても
    // 「面の上」です。**どちらを返すかは、射影の都合で決まります。**
    // **1 本の p-curve の中でそれが混ざると、曲線が飛びます。**
    //
    // 実測（`pipe_bend`）: 隣の点が v=0.125、真の中点が v=0.0625 なのに、
    // 端の点は **v=1.0**（＝0.0）で持たれていました。**0.125 から 1.0 へ
    // 動く曲線**として持つと、中点の弦は 0.5625 になり、**曲線の上の
    // どこでもありません**。
    let ((u_lo, u_hi), (v_lo, v_hi)) = surface.param_range();
    let periodic = |along_u: bool| -> bool {
        let (lo, hi) = if along_u { (u_lo, u_hi) } else { (v_lo, v_hi) };
        if hi - lo <= 0.0 {
            return false;
        }
        let middle = if along_u {
            (v_lo + v_hi) * 0.5
        } else {
            (u_lo + u_hi) * 0.5
        };
        let (low, high) = if along_u {
            (surface.evaluate(lo, middle), surface.evaluate(hi, middle))
        } else {
            (surface.evaluate(middle, lo), surface.evaluate(middle, hi))
        };
        (high - low).norm() <= tol.linear.max(1e-9)
    };
    let periodic_u = seam_endpick() && periodic(true);
    let periodic_v = seam_endpick() && periodic(false);
    let nearer_end = |value: f64, reference: f64, lo: f64, hi: f64| -> f64 {
        let span = hi - lo;
        let edge_of_domain = span * 1e-6;
        if (value - lo).abs() > edge_of_domain && (value - hi).abs() > edge_of_domain {
            return value;
        }
        if (reference - lo).abs() <= (reference - hi).abs() {
            lo
        } else {
            hi
        }
    };

    let project = |t: f64, seed: Option<Point2>, guarded: bool| -> Result<Point2, String> {
        let point = edge.evaluate_normalized(t);
        if let Some(uv) = seed.filter(|_| !seeding_off) {
            zenith_geom::work_counter::count_pcurve_projection();
            if let Ok(projection) = ExtremumEngine::point_to_surface_seeded(
                point,
                surface,
                uv.x,
                uv.y,
                32,
                tol.parametric,
            ) {
                let on_surface = projection.distance <= on_surface_limit;
                // **外れた種を捨てるとき、何を捨てて何を採るのかを出します**
                // （4-411。`ZENITH_SUBDIV_WHY=1`）。**既定の答えは変えません。**
                //
                // ①（4-410）は「細分では種を無条件に採る」に倒しました。
                // それで `pipe_bend` は直りましたが、**`linkrods` の表示メッシュ
                // が穴 0 → 480 本になりました**。どちらに倒しても片方が赤に
                // なるので、**捨てる／採るの中身を見ないと決められません。**
                if subdiv_why() && !on_surface {
                    zenith_geom::work_counter::count_pcurve_projection();
                    if let Ok(global) =
                        ExtremumEngine::point_to_surface(point, surface, 32, tol.parametric)
                    {
                        println!(
                            "  [subdiv] 種=({:.6},{:.6}) 種の答=({:.6},{:.6}) d={:.3e} / 全域=({:.6},{:.6}) d={:.3e} 幅={:.3e}",
                            uv.x, uv.y,
                            projection.u, projection.v, projection.distance,
                            global.u, global.v, global.distance,
                            on_surface_limit,
                        );
                    }
                }
                if !guarded || on_surface {
                    max_distance.set(max_distance.get().max(projection.distance));
                    let mut answer = Point2::new(projection.u, projection.v);
                    if periodic_u {
                        answer.x = nearer_end(answer.x, uv.x, u_lo, u_hi);
                    }
                    if periodic_v {
                        answer.y = nearer_end(answer.y, uv.y, v_lo, v_hi);
                    }
                    return Ok(answer);
                }
            }
        }
        zenith_geom::work_counter::count_pcurve_projection();
        let projection = ExtremumEngine::point_to_surface(point, surface, 32, tol.parametric)?;
        max_distance.set(max_distance.get().max(projection.distance));
        let mut answer = Point2::new(projection.u, projection.v);
        if let Some(uv) = seed {
            if periodic_u {
                answer.x = nearer_end(answer.x, uv.x, u_lo, u_hi);
            }
            if periodic_v {
                answer.y = nearer_end(answer.y, uv.y, v_lo, v_hi);
            }
        }
        Ok(answer)
    };

    let start = samples_per_edge.max(4);
    let mut parameters: Vec<f64> = (0..=start).map(|i| i as f64 / start as f64).collect();
    let mut uv_points: Vec<Point2> = Vec::with_capacity(parameters.len());
    // **1点目だけ全域を粗く見て、あとは直前の結果を種にします**（4-164）。
    //
    // 射影は種を渡さないと 17x17 の格子と8段の詰めを払います（1回につき
    // 曲面評価 353 回）。辺に沿って並ぶ点は互いに近いので、**2点目からは
    // 直前の (u, v) が良い出発点**です。下の細分ループは前から種を
    // 渡しています——ここだけ渡していませんでした。
    //
    // 実測（4-164、45ケース）: この口が全域を粗く見た回数は 25,227 回で、
    // 解く段の曲面評価の 2割にあたります。
    let mut previous: Option<Point2> = None;
    for t in &parameters {
        let uv = project(*t, previous, true)?;
        previous = Some(uv);
        uv_points.push(uv);
    }
    settle_seam_parameters(&mut uv_points, surface, tol);
    if std::env::var_os("ZENITH_PCURVE_TRAVEL").is_some() {
        let mut du = 0.0f64;
        let mut dv = 0.0f64;
        for pair in uv_points.windows(2) {
            du += (pair[1].x - pair[0].x).abs();
            dv += (pair[1].y - pair[0].y).abs();
        }
        let ((a, b), (c, d)) = surface.param_range();
        eprintln!(
            "PCURVETRAVEL 点 {} u 移動 {du:.6}（域 {:.6}） v 移動 {dv:.6}（域 {:.6}） 始 ({:.6},{:.6}) 終 ({:.6},{:.6}) 射影の最悪 {:.3e}",
            uv_points.len(),
            b - a,
            d - c,
            uv_points[0].x,
            uv_points[0].y,
            uv_points[uv_points.len() - 1].x,
            uv_points[uv_points.len() - 1].y,
            max_distance.get()
        );
    }

    // 弦の中点が辺から離れている区間を割る。継ぎ目をまたぐ区間はここでは
    // 詰められないので、割らずに残す。
    //
    // 走査は**通しで何度も回す**。1回の通しで各区間はたかだか1度しか割らない
    // （割った点の先へ進む）ので、詰まらない区間が予算を独り占めしない。
    //
    // 以前は1本の走査で、割った直後に同じ左半分を見直していた。辺自身が曲面
    // から公差ぎりぎり（実測 9.78e-7）離れている区間は、いくら割っても弦が
    // 公差 1e-6 を切れない。そこで **最初の区間だけを 4096 点の上限まで割り
    // 続け、残りの区間は最初の8分割のまま**という p-curve が出来ていた。
    // 3D の辺から最大 8.5e-3 離れる。皿モミ穴は 64 組中 7 組がこれで落ちて
    // いた（`countersink_range_probe`）。
    let deflection = tol.linear;
    const MAX_POINTS: usize = 4096;
    const MAX_PASSES: usize = 24;
    for _pass in 0..MAX_PASSES {
        // **答えが決まったら、そこで止めます**（4-273）。
        //
        // この関数は最後に `max_distance > on_surface_limit` なら `Err` を
        // 返します。`max_distance` は最大値なので**減りません**——一度超えたら、
        // あと何点置いても結論は変わりません。
        //
        // 止めずに割り続けていました。実測（`linkrods.step`）: p-curve を
        // 作った 2,965 本のうち **482 本が上限 4096 点に張り付き**、その
        // 射影の最悪は 3.3e-6〜4.2e-4（中央 1.2e-4）で、**受け入れ幅 1e-5 を
        // 超えています**。1点ごとに射影を1回払うので、**結論の出ている稜に
        // 稜あたり 4,000 回**払っていました（4-271 で「射影の 9割が p-curve の
        // 導出」と測った、その中身です）。
        if max_distance.get() > on_surface_limit {
            break;
        }
        let mut split_any = false;
        let mut index = 0;
        while index + 1 < parameters.len() && parameters.len() < MAX_POINTS {
            // **答えが決まったら、その場で止めます**（4-273）。
            // 周回の先頭だけで見ると、**1周のうちに上限まで行けてしまいます**
            // ——実測で、周回の先頭に置いただけでは 4096 点に張り付く稜が
            // 1本も減りませんでした。
            if max_distance.get() > on_surface_limit {
                break;
            }
            let (t0, t1) = (parameters[index], parameters[index + 1]);
            let middle = (t0 + t1) * 0.5;
            let chord = uv_points[index] + (uv_points[index + 1] - uv_points[index]) * 0.5;
            let at_fraction = |fraction: f64| -> f64 {
                let uv = uv_points[index]
                    + (uv_points[index + 1] - uv_points[index]) * fraction;
                let t = t0 + (t1 - t0) * fraction;
                (surface.evaluate(uv.x, uv.y) - edge.evaluate_normalized(t)).norm()
            };
            // **区間を 1 点ではなく数点で見る口**（4-546。
            // `ZENITH_SUBDIV_QUARTERS=1`。**既定では走りません**）。
            //
            // **中点だけで測る細分は、中点で消える誤差を見つけられません。**
            // 実測（4-546、`linkrods` の面24 / `pcurve_span_probe`）——
            // **区間の中で、両端ゼロ・真ん中もゼロ・1/4 と 3/4 で 5.5e-4**。
            // **山が 2 つあって、節が真ん中にあり**、**中点法はその節を
            // ちょうど踏んで**「割らなくてよい」と言い続けます。
            // **9 点のまま終わり**、**検証は 30 点で見るので 5.6e-4 を見つけます。**
            //
            // **偶然ではありません**——**対称な配置では、中点は差の零点に
            // なりがち**です。
            // **中点を避けて、1 点だけで測る口**（4-558。
            // `ZENITH_SUBDIV_THIRD=1`。**既定では走りません**）。
            //
            // **`SUBDIV_QUARTERS` は 3 点の最大**を取るので、**いちばん
            // よく見つけ、いちばんよく割ります**——**割れば p-curve が
            // 細かくなり、トリムがずれて縫合が壊れます**（4-546、4-551）。
            //
            // **見つけたいのは「中点で消える誤差」**（4-552: 区間の中は
            // 両端ゼロ・中点ゼロ・1/4 と 3/4 で山）。**なら、中点を
            // 外した 1 点で足ります**——**測る回数は今までと同じ**で、
            // **節を踏まないぶんだけ、素直な物差し**になります。
            let strayed = if std::env::var_os("ZENITH_SUBDIV_QUARTERS").is_some() {
                at_fraction(0.25).max(at_fraction(0.5)).max(at_fraction(0.75))
            } else if std::env::var_os("ZENITH_SUBDIV_THIRD").is_some() {
                at_fraction(1.0 / 3.0)
            } else {
                (surface.evaluate(chord.x, chord.y) - edge.evaluate_normalized(middle)).norm()
            };

            // **届かない目標は追いません**（4-273）。
            //
            // 割って縮むのは**弦の誤差**です。**稜そのものが曲面から離れて
            // いるぶん**は、いくら割っても縮みません——`strayed` は
            // 「uv の中点を曲面に写した点」と「稜の中点」の距離なので、
            // **稜と曲面の隔たりが床**になります。
            //
            // 実測（`linkrods.step`）: 上限 4096 点に張り付いた 2,525 本の
            // うち **2,502 本は射影が受け入れ幅 1e-5 の内側**でした。
            // **割るのが無駄だったのではなく、割っても届かない**——4-258 で
            // 見た「細分しても縮まない」と同じ形です。
            //
            // ここが 0 に近い稜（自分で作った立体はほとんどそう）では、
            // `deflection` がそのまま効くので**何も変わりません**。
            // **床（`max_distance`）を無効にして測る口**（4-800の
            // 「次に見る人への引き渡し②」。`ZENITH_NO_MAXDIST_FLOOR=1`、
            // 既定オフ）。**実測済み（4-802）**: この口を立てると、
            // H8の`A−B`が175秒後に断られる（縫合で未対合の稜7本）
            // ——**床は、今は実際に正しさを支えている**。**これより
            // 先の実装変更（床を区間ごとにする等）に進むなら、まず
            // この断りの中身（どの稜が、どちらの食い違いで対合に
            // 失敗しているか）を読むことから**。この口は診断専用
            // として残し、既定には決して入れない。
            let reachable = if std::env::var_os("ZENITH_NO_MAXDIST_FLOOR").is_some() {
                deflection
            } else {
                deflection.max(max_distance.get() * 1.05)
            };
            // **床（`max_distance`）が、本当は`deflection`を超えている
            // ずれを見逃す回数を数える口**（4-799の副産物。
            // `ZENITH_MAXDIST_FLOOR_WHY=1`、既定オフ、答えは変えない）。
            //
            // `strayed > deflection`（本来なら気になる大きさ）だが
            // `strayed <= reachable`（床に救われて割らない）だった回数。
            // **床がどれだけの頻度で「本来の許容」より緩い基準として
            // 効いているか**を、実在の検体で測るための診断。
            if std::env::var_os("ZENITH_MAXDIST_FLOOR_WHY").is_some()
                && strayed > deflection
                && strayed <= reachable
            {
                eprintln!(
                    "MAXDISTFLOOR 稜 {} 区間 {index} t {t0:.6}..{t1:.6} strayed={strayed:.6e} deflection={deflection:.6e} reachable={reachable:.6e}（床に救われた）",
                    edge.edge.id
                );
            }
            if strayed <= reachable || (t1 - t0) <= 1e-9 {
                index += 1;
                continue;
            }

            // **①の前に戻して測るための切替**（4-411。`ZENITH_SUBDIV_GUARD=1`）。
            // ①は `linkrods` の表示メッシュを穴 0 → 480 本にしました。
            // **どちらに倒すかを、組み合わせで測るために要ります。**
            let uv = project(middle, Some(chord), subdiv_guard())?;
            // **受け入れ幅を超えた区間を名指しする口**（4-612。
            // `ZENITH_PCURVE_STRAY=1`。**既定では走りません**）。
            //
            // **`PCURVEWHY` は「最悪 8.000e0」とだけ言います**——
            // **どの区間で、どんな種で、そうなったのかを言いません。**
            // **`pipe_bend` の壁（面 3）は、これで p-curve を作れず、
            // 共有しない経路へ落ちて穴 240 本になっていました**（4-611）。
            if std::env::var_os("ZENITH_PCURVE_STRAY").is_some() {
                let strayed_now =
                    (surface.evaluate(uv.x, uv.y) - edge.evaluate_normalized(middle)).norm();
                if strayed_now > on_surface_limit {
                    eprintln!(
                        "PCURVESTRAY 稜 {} 区間 {index} t {t0:.6}..{t1:.6} 種 uv ({:.6},{:.6}) → uv ({:.6},{:.6}) 隔たり {strayed_now:.6e}",
                        edge.edge.id, chord.x, chord.y, uv.x, uv.y
                    );
                    eprintln!(
                        "PCURVESTRAY   両端の uv ({:.6},{:.6}) / ({:.6},{:.6})",
                        uv_points[index].x,
                        uv_points[index].y,
                        uv_points[index + 1].x,
                        uv_points[index + 1].y
                    );
                }
            }
            // 継ぎ目をまたぐ区間は、割っても弦が縮まない。無限に割らないよう抜ける。
            // パラメータ空間で湾曲する曲線（有理パッチ上の直線など）の膨らみを
            // 誤認してスキップしないよう、区間長に応じたマージンを設ける。
            let before = uv_points[index];
            let after = uv_points[index + 1];
            let margin =
                ((after.x - before.x).abs().max((after.y - before.y).abs()) * 0.5).max(1e-4);
            let inside = uv.x >= before.x.min(after.x) - margin
                && uv.x <= before.x.max(after.x) + margin
                && uv.y >= before.y.min(after.y) - margin
                && uv.y <= before.y.max(after.y) + margin;
            if !inside {
                index += 1;
                continue;
            }

            parameters.insert(index + 1, middle);
            uv_points.insert(index + 1, uv);
            split_any = true;
            // 割ってできた点の先へ進む。両側の半分は次の通しで見る。
            index += 2;
        }

        if !split_any || parameters.len() >= MAX_POINTS {
            break;
        }
    }

    // **細分が何で止まったかを出す口**（`ZENITH_PCURVE_WHY=1`）。
    //
    // 4-235 で「p-curve が稜から離れる量が、桁 0.01 で 1.078e-6」と分かった
    // ので、**止めどころなのか、点数の上限なのか、射影の精度なのか**を
    // 分けるために置きます。実測（4-236）: **点は 9 点、射影の最悪は
    // 1.2e-11〜1.3e-9、止めどころは 1.000e-6**——止めているのは弦の許容です。
    if std::env::var_os("ZENITH_PCURVE_WHY").is_some() {
        // **曲面の指紋も出します**（4-242）。同じ稜でも、面が違えば曲面が
        // 違います。**どの曲面へ射影した値なのか**が分からないと、外から
        // 測った値と突き合わせられません（4-241 で 8 倍の食い違いが出ました）。
        let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
        let span = {
            let corners = [
                surface.evaluate(u_min, v_min),
                surface.evaluate(u_max, v_min),
                surface.evaluate(u_min, v_max),
                surface.evaluate(u_max, v_max),
            ];
            let mut worst = 0.0f64;
            for (index, left) in corners.iter().enumerate() {
                for right in corners.iter().skip(index + 1) {
                    worst = worst.max((right - left).norm());
                }
            }
            worst
        };
        eprintln!(
            "PCURVEWHY 稜 {} 点 {}（上限 {MAX_POINTS}）、止めどころ {deflection:.3e}、射影の最悪 {:.3e}、受け入れ幅 {on_surface_limit:.3e}、曲面の差し渡し {span:.6}、制御点 {}x{}",
            edge.edge.id,
            parameters.len(),
            max_distance.get(),
            surface.control_points.len(),
            surface.control_points.first().map(|row| row.len()).unwrap_or(0)
        );
    }

    if max_distance.get() > on_surface_limit {
        return Err(format!(
            "Edge {} projection to NURBS surface exceeds tolerance; max distance {:.6e}",
            edge.edge.id,
            max_distance.get()
        ));
    }

    // 1次のクランプ節点列。節点をとった辺のパラメータをそのまま使う。
    let mut knots = Vec::with_capacity(parameters.len() + 2);
    knots.push(parameters[0]);
    knots.extend(parameters.iter().copied());
    knots.push(parameters[parameters.len() - 1]);

    NurbsCurve2::new(
        1,
        uv_points
            .into_iter()
            .map(ControlPoint2::unweighted)
            .collect(),
        KnotVector::new(knots),
    )
}

/// Rewrites parameters that landed on a seam so the run reads as one path.
///
/// A point on the seam of a closed surface has two names, one at each end of
/// the domain, and the projection has no reason to prefer either. When a run of
/// samples picks the far one for its first point and the near one for the rest,
/// the straight line joining them in parameter space crosses the whole domain,
/// and the p-curve sweeps right round the surface between two neighbouring
/// samples. That is where the twenty-unit gap on a radius-ten sphere came from:
/// not an approximation, but a curve going the wrong way round.
///
/// Samples away from a seam are unambiguous, so they are the ones to trust; a
/// seam sample is moved to whichever end sits nearer them. A run that is all
/// seam is already consistent and is left alone.
fn settle_seam_parameters(uv_points: &mut [Point2], surface: &NurbsSurface3, tol: &Tolerance) {
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    settle_seam_axis(uv_points, u_min, u_max, tol, surface, true);
    settle_seam_axis(uv_points, v_min, v_max, tol, surface, false);
}

fn settle_seam_axis(
    uv_points: &mut [Point2],
    min: f64,
    max: f64,
    tol: &Tolerance,
    surface: &NurbsSurface3,
    along_u: bool,
) {
    let span = max - min;
    if span <= 0.0 || uv_points.len() < 2 {
        return;
    }
    let edge_of_domain = span * 1e-9;
    let coordinate = |uv: &Point2| if along_u { uv.x } else { uv.y };

    let at_seam: Vec<bool> = uv_points
        .iter()
        .map(|uv| {
            let value = coordinate(uv);
            (value - min).abs() <= edge_of_domain || (value - max).abs() <= edge_of_domain
        })
        .collect();

    // 端に居ない標本が一つも無ければ、寄せる先が無い。全部が継ぎ目上なら
    // すでに揃っている。
    if at_seam.iter().all(|seam| *seam) || at_seam.iter().all(|seam| !*seam) {
        return;
    }

    for index in 0..uv_points.len() {
        if !at_seam[index] {
            continue;
        }
        // 一番近い、端に居ない標本を基準にする。
        let Some(reference) = (0..uv_points.len())
            .filter(|other| !at_seam[*other])
            .min_by_key(|other| other.abs_diff(index))
            .map(|other| coordinate(&uv_points[other]))
        else {
            continue;
        };

        let nearer = if (reference - min).abs() <= (reference - max).abs() {
            min
        } else {
            max
        };
        let current = coordinate(&uv_points[index]);
        if (current - nearer).abs() <= edge_of_domain {
            continue;
        }

        // 両端が同じ点を指していることを確かめてから置き換える。継ぎ目でない
        // 端をまたいでしまうと、面から外れた p-curve になる。
        let other_end = uv_points[index];
        let moved = if along_u {
            Point2::new(nearer, other_end.y)
        } else {
            Point2::new(other_end.x, nearer)
        };
        let before = surface.evaluate(other_end.x, other_end.y);
        let after = surface.evaluate(moved.x, moved.y);
        if (after - before).norm() > tol.linear.max(1e-9) {
            continue;
        }

        uv_points[index] = moved;
    }
}

fn project_to_plane_uv(point: Point3, plane: &PlaneSurface3) -> Point2 {
    let rel = point - plane.origin;
    let uu = plane.u_axis.dot(&plane.u_axis);
    let uv = plane.u_axis.dot(&plane.v_axis);
    let vv = plane.v_axis.dot(&plane.v_axis);
    let ru = rel.dot(&plane.u_axis);
    let rv = rel.dot(&plane.v_axis);
    let det = uu * vv - uv * uv;

    if det.abs() <= 1e-15 {
        return Point2::new(0.0, 0.0);
    }

    Point2::new((ru * vv - rv * uv) / det, (rv * uu - ru * uv) / det)
}

fn reverse_knot_vector(knots: &KnotVector, degree: usize) -> KnotVector {
    let u_min = knots.start_param(degree);
    let num_ctrl_pts = knots.knots.len() - degree - 1;
    let u_max = knots.end_param(num_ctrl_pts);
    let reversed = knots
        .knots
        .iter()
        .rev()
        .map(|k| u_min + u_max - *k)
        .collect();
    KnotVector::new(reversed)
}

fn validate_plane_pcurve_loop(
    plane: &PlaneSurface3,
    loop_name: &str,
    wire: &Wire,
    pcurve_loop: &FacePcurveLoop,
    tol: &Tolerance,
    samples_per_edge: usize,
    report: &mut PcurveValidationReport,
) {
    if wire.edges.len() != pcurve_loop.segments.len() {
        report.errors.push(format!(
            "{loop_name} loop has {} edges but {} p-curve segments",
            wire.edges.len(),
            pcurve_loop.segments.len()
        ));
        report.mismatch_count += 1;
        return;
    }

    let samples = samples_per_edge.max(2);
    // **大きさに比例させます**（4-212）。小さいほうへは効かせません。
    let allowance = tol.linear * wire_extent(wire).max(1.0);
    for (edge_index, (edge, pcurve)) in wire
        .edges
        .iter()
        .zip(pcurve_loop.segments.iter())
        .enumerate()
    {
        let (t_min, t_max) = pcurve.curve.param_range();
        for i in 0..=samples {
            let normalized_t = i as f64 / samples as f64;
            let pcurve_t = t_min + normalized_t * (t_max - t_min);
            let uv = pcurve.curve.evaluate(pcurve_t);
            let point_from_pcurve = plane.evaluate(uv.x, uv.y);
            let point_from_edge = edge.evaluate_normalized(normalized_t);
            let distance = (point_from_pcurve - point_from_edge).norm();

            report.sampled_point_count += 1;
            report.max_distance = report.max_distance.max(distance);

            if distance > allowance {
                report.mismatch_count += 1;
                // **その p-curve が何点の折れ線か**も出します（4-562。
                // `ZENITH_PCURVE_POINTS=1`）。**初期の刻みのままなら細分が
                // 走っていません**、**上限 4096 なら張り付いています**。
                // **どちらなのかで、直す場所が変わります。**
                if std::env::var_os("ZENITH_PCURVE_POINTS").is_some() {
                    eprintln!(
                        "PCURVEPOINTS {loop_name} 稜{edge_index}: 外れ {distance:.6e} 許容 {allowance:.6e} 制御点 {} 次数 {}",
                        pcurve.curve.control_points.len(),
                        pcurve.curve.degree
                    );
                }
                report.errors.push(format!(
                    "{loop_name} loop edge {edge_index} p-curve differs from 3D edge by {distance:.6e} (allowed {allowance:.6e})"
                ));
            }
        }
    }
}

/// ワイヤが張っている大きさ（境界箱の対角）。
///
/// **公差を大きさに比例させるために使います。** p-curve が 3D の稜からどれだけ
/// 離れてよいかは、**絶対の長さでは決められません**——4 m の部品に 1e-6 を
/// 要求すると、相対では 2.5e-10 です。NURBS の当てはめはそこまで出ません。
///
/// 実測（4-212）: 直交する2円柱の差を、同じ形のまま 100 倍にすると
/// **`p-curve differs from 3D edge by 1.008e-5`** で断られました。相対では
/// 1e-7 で、1倍のときに通っている値と同じです。**桁を変えただけで断られる**
/// のは、公差の付け方の問題です。
///
/// **小さいほうへは効かせません**（`max(1.0)`）。1 未満で比例させると、
/// いま通っているものが通らなくなります。ここは「大きい模型で緩める」
/// だけの直しです。
fn wire_extent(wire: &Wire) -> f64 {
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for oriented in &wire.edges {
        for fraction in [0.0, 0.5, 1.0] {
            let point = oriented.evaluate_normalized(fraction);
            min = Point3::new(min.x.min(point.x), min.y.min(point.y), min.z.min(point.z));
            max = Point3::new(max.x.max(point.x), max.y.max(point.y), max.z.max(point.z));
        }
    }
    if !min.x.is_finite() || !max.x.is_finite() {
        return 1.0;
    }
    (max - min).norm()
}

fn validate_face_pcurve_loop(
    face: &Face,
    loop_name: &str,
    wire: &Wire,
    pcurve_loop: &FacePcurveLoop,
    tol: &Tolerance,
    samples_per_edge: usize,
    report: &mut PcurveValidationReport,
) {
    if wire.edges.len() != pcurve_loop.segments.len() {
        report.errors.push(format!(
            "{loop_name} loop has {} edges but {} p-curve segments",
            wire.edges.len(),
            pcurve_loop.segments.len()
        ));
        report.mismatch_count += 1;
        return;
    }

    let samples = samples_per_edge.max(2);
    // 曲面側は、もともと `tol.linear * 10` を許していました。大きさに比例
    // させたうえで、その 10 倍も残します（曲面の p-curve は平面より難しい）。
    let allowance = tol.linear.max(1e-6) * 10.0 * wire_extent(wire).max(1.0);
    for (edge_index, (edge, pcurve)) in wire
        .edges
        .iter()
        .zip(pcurve_loop.segments.iter())
        .enumerate()
    {
        let (t_min, t_max) = pcurve.curve.param_range();
        for i in 0..=samples {
            let normalized_t = i as f64 / samples as f64;
            let pcurve_t = t_min + normalized_t * (t_max - t_min);
            let uv = pcurve.curve.evaluate(pcurve_t);
            let point_from_pcurve = match &face.geometry {
                FaceGeometry::Plane(plane) => plane.evaluate(uv.x, uv.y),
                FaceGeometry::Nurbs(surface) => surface.evaluate(uv.x, uv.y),
                _ => {
                    report.errors.push(
                        "p-curve validation is not implemented for this face geometry".to_string(),
                    );
                    report.mismatch_count += 1;
                    return;
                }
            };
            let point_from_edge = edge.evaluate_normalized(normalized_t);
            let distance = (point_from_pcurve - point_from_edge).norm();

            report.sampled_point_count += 1;
            report.max_distance = report.max_distance.max(distance);

            if distance > allowance {
                report.mismatch_count += 1;
                // **その p-curve が何点の折れ線か**も出します（4-562。
                // `ZENITH_PCURVE_POINTS=1`）。**初期の刻みのままなら細分が
                // 走っていません**、**上限 4096 なら張り付いています**。
                // **どちらなのかで、直す場所が変わります。**
                if std::env::var_os("ZENITH_PCURVE_POINTS").is_some() {
                    eprintln!(
                        "PCURVEPOINTS {loop_name} 稜{edge_index}: 外れ {distance:.6e} 許容 {allowance:.6e} 制御点 {} 次数 {}",
                        pcurve.curve.control_points.len(),
                        pcurve.curve.degree
                    );
                }
                report.errors.push(format!(
                    "{loop_name} loop edge {edge_index} p-curve differs from 3D edge by {distance:.6e} (allowed {allowance:.6e})"
                ));
            }
        }
    }
}

fn sampled_surface_distance<S: Surface3>(point: Point3, surface: &S, samples: usize) -> f64 {
    let ((u_min, u_max), (v_min, v_max)) = surface.param_range();
    let steps = samples.max(2);

    // **粗い格子で、いちばん近い升を選ぶ。**
    let mut min_distance = f64::INFINITY;
    let mut best = (u_min, v_min);
    for i in 0..=steps {
        let u = u_min + (i as f64 / steps as f64) * (u_max - u_min);
        for j in 0..=steps {
            let v = v_min + (j as f64 / steps as f64) * (v_max - v_min);
            let distance = (surface.evaluate(u, v) - point).norm();
            if distance < min_distance {
                min_distance = distance;
                best = (u, v);
            }
        }
    }

    // **そのまわりを、刻みながら見直す**（4-416）。
    //
    // **ここは「面の上にあるか」を判定する段**です。**格子だけで
    // 止めると、測っているのは曲面までの距離ではなく、
    // 「256 個の標本のうちいちばん近いものまでの距離」**になります。
    //
    // **正しい立体が、格子の粗さだけで断られていました**——実測（4-416）:
    // **10x10 の平らな Coons パッチ**を厚くすると、**縁の直線は
    // 曲面の上にちょうど乗っている**（密に標本して確かめました。
    // 曲面の z は全域で 0）のに、**8.203e-2 外れている**と報告され、
    // 48 件の検査落ちで断られます。**制御点が等間隔のときだけ通る**
    // のは、**そのときだけ標本が縁の点と同じ所に落ちる**からでした。
    //
    // **NURBS の面は、ここを通りません**——そちらは
    // `ExtremumEngine::point_to_surface` で本物の射影をします。
    // **粗いままだったのは Coons / Gordon / Triangular** です。
    //
    // **升の幅を半分にして、その中を 3x3 で見る**、を繰り返します。
    // **微分は要りません**ので、どの曲面にも同じように効きます。
    //
    // **段数は 30 です。** **8 段では足りませんでした**（4-416 で
    // 実測）——**同じ平らなパッチで、8 段だと 3.1e-4、40 段だと
    // 6.7e-14**。**縁は本当に曲面の上に乗っています。**
    // **8 段のままだと、1e-6 の受け入れ幅には 2 桁届かず、
    // 「正しい立体を断る」ほうは直りません。**
    //
    // 30 段は幅を 2^-30（≈ 9.3e-10）倍にします。**費用は 1 点あたり
    // 240 回の評価**で、**格子の 289 回とほぼ同じ**です。
    let mut half_u = (u_max - u_min) / steps as f64;
    let mut half_v = (v_max - v_min) / steps as f64;
    for _ in 0..30 {
        half_u *= 0.5;
        half_v *= 0.5;
        let (centre_u, centre_v) = best;
        for i in -1i32..=1 {
            for j in -1i32..=1 {
                if i == 0 && j == 0 {
                    continue;
                }
                let u = (centre_u + half_u * i as f64).clamp(u_min, u_max);
                let v = (centre_v + half_v * j as f64).clamp(v_min, v_max);
                let distance = (surface.evaluate(u, v) - point).norm();
                if distance < min_distance {
                    min_distance = distance;
                    best = (u, v);
                }
            }
        }
    }

    min_distance
}

/// Samples every edge of a loop at interior parameters as well as its ends.
///
/// `Wire::sample_points` shortcuts linear edges to their endpoints, which is
/// right for display but hides a chord drawn across a curved face.
fn dense_loop_points(wire: &Wire, samples_per_edge: usize) -> Vec<(Point3, f64, f64)> {
    let steps = samples_per_edge.max(2);
    let mut points = Vec::with_capacity(wire.edges.len() * (steps + 1));
    for edge in &wire.edges {
        for step in 0..=steps {
            // **どの稜から来た点か**を、粗さの形で連れて行きます（4-550）。
            // **点だけ渡すと、その点がどれだけ外れてよいかが分かりません。**
            points.push((
                edge.evaluate_normalized(step as f64 / steps as f64),
                edge.edge.tolerance,
                // **その稜の端から端までの距離**（4-554）。**短すぎる稜は
                // 稜ではありません**——**点が何か所で外れたか**ではなく
                // **1 本の稜が何回標本されたか**を見分けるのに要ります。
                (edge.edge.end_vertex.point - edge.edge.start_vertex.point).norm(),
            ));
        }
    }
    points
}

/// Whether two edge uses run along the same curve, either way round.
///
/// The midpoint is what separates two edges that share both vertices: a torus
/// written as one face has a seam the long way round and a seam the short way,
/// and both begin and end at the same point.
fn same_edge_geometry(a: &OrientedEdge, b: &OrientedEdge, tol: f64) -> bool {
    if (a.evaluate_normalized(0.5) - b.evaluate_normalized(0.5)).norm() > tol {
        return false;
    }
    let (a_start, a_end) = (a.start_vertex().point, a.end_vertex().point);
    let (b_start, b_end) = (b.start_vertex().point, b.end_vertex().point);
    let close = |left: Point3, right: Point3| (left - right).norm() <= tol;
    close(a_start, b_start) && close(a_end, b_end) || close(a_start, b_end) && close(a_end, b_start)
}

/// **種渡しを切る口**（`ZENITH_NO_PCURVE_SEED` / `ZENITH_NO_BOUNDARY_SEED`）。
///
/// 4-410 で、`shape_variety_probe` の `pipe_bend` が **1579.136704 →
/// 335.103216** に落ちていたのを追ったとき、**種渡しがそれを起こして
/// いるのか**を切り分けるのに要りました。**射影の口は 1 点ごとに呼ばれる**
/// ので、**環境変数はここで 1 度だけ読みます**（毎回読むと、切り分けの
/// ために測定そのものを重くします）。
///
/// **既定は「種を渡す」です。** この口は診断用で、答えを変える口では
/// ありません——**切っても答えが変わらないなら、原因は種ではありません**。
fn pcurve_seeding_off() -> bool {
    static OFF: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *OFF.get_or_init(|| std::env::var_os("ZENITH_NO_PCURVE_SEED").is_some())
}

fn boundary_seeding_off() -> bool {
    static OFF: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *OFF.get_or_init(|| std::env::var_os("ZENITH_NO_BOUNDARY_SEED").is_some())
}

/// **`ZENITH_SUBDIV_THIRD`の理論上の危うさ（4-558・4-779・4-789）を、
/// 実際に組み立てて確かめる**（ROADMAP柱①）。
///
/// これまでの測定（H8自身・90件クロス検体・41配置の恒等式・極端な
/// 縦横比）は、**どれも「たまたま踏まなかった」のか「そもそも踏む配置が
/// 存在しない」のかを区別できていなかった**。ここでは数式から逆算して
/// 「踏む配置」を直接作る。
///
/// # 仕組み
///
/// `project_edge_to_nurbs_pcurve`の細分判定は、区間を1点（既定は中点、
/// `SUBDIV_THIRD`なら1/3点）だけ見て「弦が辺から離れているか」を測る。
/// **辺の、支持曲面からの外れ（z方向）を t の3次多項式**
/// `p(t) = C・t・(t-1/3)・(t-1)` に選べば、`p`はちょうど t=0, 1/3, 1 で
/// 0になる——**最初の細分（4区間: [0,.25][.25,.5][.5,.75][.75,1]）の
/// うち、2番目の区間[.25,.5]は、その区間内の「1/3点」（局所分数1/3、
/// 大域t=1/3）がちょうど`p`の根に乗る**。
///
/// 曲面は平面 z=0（解析的に正確、射影のぶれが入らない）、辺の x,y は
/// tに線形（弦の線形補間と完全に一致するので、x,y方向のずれは0。
/// ずれは z=p(t)だけ）。
#[cfg(test)]
mod subdiv_third_danger_tests {
    use super::*;
    use crate::edge::Edge;
    use crate::vertex::Vertex;
    use zenith_geom::{ControlPoint3, NurbsCurve3};

    /// 4本の次数3Bezierを繋いだB-spline（内部ノット重複度3＝C0接続）。
    /// 区間[0,.25]・[.5,.75]・[.75,1]はz=0のまま平坦——`project_edge_
    /// to_nurbs_pcurve`が最初に作る4分割の荒い格子点（0・.25・.5・.75・1）
    /// では、どの区間もちょうどz=0（辺は曲面に乗っている）。
    ///
    /// 区間[.25,.5]だけ、局所分数fでp(f)=C・f・(f-1/3)・(f-1)の
    /// Bezier（z0=0・z1=C/9・z2=-2C/9・z3=0）——**局所1/3点（大域
    /// t=1/3）がちょうど根に乗る**。中点(f=0.5)・四分点(f=0.25,0.75)は
    /// 根ではなく、はっきりした値を持つ。
    ///
    /// 他の区間を厳密に0に保つことで、`max_distance`（「届かない目標は
    /// 追わない」の床）が汚染されず、区間[.25,.5]自身の信号だけで
    /// 判定が決まる。x(t)=t・y(t)=0.5は全区間で共通（各BezierのB制御点を
    /// 等間隔の値に置くだけで線形・定数が正確に再現される）。
    fn adversarial_edge(c: f64) -> OrientedEdge {
        let breaks = [0.0, 0.25, 0.5, 0.75, 1.0];
        // 区間[.25,.5]の局所Bezier z 制御点（セグメント1）。他は平坦(0)。
        let bump_z = [0.0, c / 9.0, -2.0 * c / 9.0, 0.0];
        let seg_z: [[f64; 4]; 4] = [[0.0; 4], bump_z, [0.0; 4], [0.0; 4]];

        // 13個の制御点（4セグメント×4点、隣接セグメントは1点共有）。
        let mut control_points: Vec<ControlPoint3> = Vec::with_capacity(13);
        for seg in 0..4 {
            let (a, b) = (breaks[seg], breaks[seg + 1]);
            let start_index = if seg == 0 { 0 } else { 1 };
            for k in start_index..4 {
                let x = a + (b - a) * (k as f64 / 3.0);
                let z = seg_z[seg][k];
                control_points.push(ControlPoint3::unweighted(Point3::new(x, 0.5, z)));
            }
        }
        assert_eq!(control_points.len(), 13, "4セグメント・共有点ぶんの制御点数");

        // ノット: 端は重複度4（クランプ）、内部の3breakはそれぞれ重複度3
        // （次数と同じ＝C0接続、各区間が独立したBezierとして評価される）。
        let mut knots = vec![0.0; 4];
        for &b in &breaks[1..4] {
            knots.extend([b, b, b]);
        }
        knots.extend([1.0; 4]);
        let knots = KnotVector::new(knots);
        let curve = NurbsCurve3::new(3, control_points, knots).expect("valid bezier-spline");

        let start_point = curve.evaluate(0.0);
        let end_point = curve.evaluate(1.0);
        let start_vertex = Vertex::new(start_point, 1e-6);
        let end_vertex = Vertex::new(end_point, 1e-6);
        let edge = Edge::new(curve, start_vertex, end_vertex, 1e-6);
        OrientedEdge::new(edge, Orientation::Forward)
    }

    /// 平面 z=0（u,v∈[0,1]）を、次数1の2x2格子で作る。
    fn plane_surface() -> NurbsSurface3 {
        let row = |u: f64| {
            vec![
                ControlPoint3::unweighted(Point3::new(u, 0.0, 0.0)),
                ControlPoint3::unweighted(Point3::new(u, 1.0, 0.0)),
            ]
        };
        NurbsSurface3 {
            degree_u: 1,
            degree_v: 1,
            control_points: vec![row(0.0), row(1.0)],
            knots_u: KnotVector::clamped_uniform(2, 1),
            knots_v: KnotVector::clamped_uniform(2, 1),
        }
    }

    /// p-curveを細かく（1000点）走査し、実際の3次元でのずれの最大値を測る。
    /// `project_edge_to_nurbs_pcurve`自身の判定（1点サンプル）を信じず、
    /// 独立した密な標本で検算する。
    fn worst_real_deviation(pcurve: &NurbsCurve2, edge: &OrientedEdge, surface: &NurbsSurface3) -> f64 {
        let (t0, t1) = pcurve.param_range();
        (0..=1000)
            .map(|i| {
                let t = t0 + (t1 - t0) * (i as f64 / 1000.0);
                let uv = pcurve.evaluate(t);
                let normalized = (t - t0) / (t1 - t0).max(1e-300);
                let on_surface = surface.evaluate(uv.x, uv.y);
                let on_edge = edge.evaluate_normalized(normalized);
                (on_surface - on_edge).norm()
            })
            .fold(0.0_f64, f64::max)
    }

    /// 区間(0.25, 0.5)の中に、内部の分割点（ノット）が1本もできなかった
    /// ことを確かめる——「割る価値がないと判定し続けた」ことの直接証拠。
    fn has_internal_split_in(pcurve: &NurbsCurve2, lo: f64, hi: f64) -> bool {
        pcurve
            .knots
            .knots
            .iter()
            .any(|&k| k > lo + 1e-9 && k < hi - 1e-9)
    }

    /// **本題**: 区間[0.25,0.5]の局所1/3点（大域t=1/3）がちょうど
    /// `p(t)=C・t・(t-1/3)・(t-1)`の根に乗るよう仕込むと、
    /// `ZENITH_SUBDIV_THIRD`は**最初の1回の判定から**この区間を
    /// 「ずれ0」と見て、一度も割らない。既定（中点）・
    /// `ZENITH_SUBDIV_QUARTERS`はどちらも最初の判定で「ずれが大きい」
    /// と正しく見抜き、少なくとも1回は割る。
    ///
    /// （最終的な収束の質——何回割って、どこまでtolに近づくか——は
    /// 別の仕組み「届かない目標は追わない」床の影響も受け、
    /// この検体ではその床自体に別の課題がある可能性も見えた。
    /// ここで確かめるのは、その手前の**最初の一手が割れたかどうか**
    /// という、`SUBDIV_THIRD`固有の見落としだけに絞った主張。）
    #[test]
    fn subdiv_third_misses_a_real_stray_that_midpoint_and_quarters_catch() {
        let c = 1.0;
        let edge = adversarial_edge(c);
        let surface = plane_surface();
        let tol = Tolerance::default();

        std::env::remove_var("ZENITH_SUBDIV_QUARTERS");
        std::env::remove_var("ZENITH_SUBDIV_THIRD");
        let default_pcurve =
            project_edge_to_nurbs_pcurve(&edge, &surface, &tol, 4, 1.0).expect("default pcurve");
        let default_worst = worst_real_deviation(&default_pcurve, &edge, &surface);

        std::env::set_var("ZENITH_SUBDIV_QUARTERS", "1");
        let quarters_pcurve =
            project_edge_to_nurbs_pcurve(&edge, &surface, &tol, 4, 1.0).expect("quarters pcurve");
        let quarters_worst = worst_real_deviation(&quarters_pcurve, &edge, &surface);
        std::env::remove_var("ZENITH_SUBDIV_QUARTERS");

        std::env::set_var("ZENITH_SUBDIV_THIRD", "1");
        let third_pcurve =
            project_edge_to_nurbs_pcurve(&edge, &surface, &tol, 4, 1.0).expect("third pcurve");
        let third_worst = worst_real_deviation(&third_pcurve, &edge, &surface);
        std::env::remove_var("ZENITH_SUBDIV_THIRD");

        let default_split = has_internal_split_in(&default_pcurve, 0.25, 0.5);
        let quarters_split = has_internal_split_in(&quarters_pcurve, 0.25, 0.5);
        let third_split = has_internal_split_in(&third_pcurve, 0.25, 0.5);

        eprintln!(
            "SUBDIVTHIRDDANGER 区間(0.25,0.5)を割ったか: 既定={default_split}（最悪ずれ{default_worst:.6e}） \
             QUARTERS={quarters_split}（最悪ずれ{quarters_worst:.6e}） \
             THIRD={third_split}（最悪ずれ{third_worst:.6e}）"
        );

        assert!(
            default_split,
            "既定（中点）が区間(0.25,0.5)を一度も割らなかった——仕込みが効いていない可能性"
        );
        assert!(
            quarters_split,
            "QUARTERSが区間(0.25,0.5)を一度も割らなかった——仕込みが効いていない可能性"
        );
        // **本題の主張**: THIRDは、局所1/3点がちょうど根に乗るせいで、
        // 最初の判定から「ずれ0」と見て、一度も割らない。
        assert!(
            !third_split,
            "THIRDが区間(0.25,0.5)を割った——狙った見落としが起きていない"
        );
    }
}
