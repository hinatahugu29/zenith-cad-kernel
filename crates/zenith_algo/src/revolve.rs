use zenith_geom::{ControlPoint3, KnotVector, NurbsCurve3, NurbsSurface3};
use zenith_math::{Point3, Tolerance, Vec3, Vec3Ext};

/// 回転体（Revolve）モデリングアルゴリズム
pub struct RevolveBuilder;

impl RevolveBuilder {
    /// 3次元NURBS曲線を軸まわりに回転させて有理NURBS回転曲面を生成
    /// `axis_origin`: 回転軸上の点, `axis_dir`: 回転軸ベクトル, `angle_rad`: 回転角度 (0 < angle <= 2*PI)
    pub fn revolve_curve(
        curve: &NurbsCurve3,
        axis_origin: Point3,
        axis_dir: Vec3,
        angle_rad: f64,
        _tol: &Tolerance,
    ) -> Result<NurbsSurface3, String> {
        let axis_dir = axis_dir
            .try_normalize_safe(1e-12)
            .ok_or("Axis direction is zero")?;
        let num_u = curve.control_points.len();
        let degree_u = curve.degree;

        // 4セグメント（90度ごと）の有理B-Spline円弧回転（The NURBS Book Algorithm A8.1）
        // 簡易実装として4分割の等価NURBS回転グリッドを構築
        let num_segments = 4;
        let d_theta = angle_rad / num_segments as f64;
        let num_v = 2 * num_segments + 1;
        let degree_v = 2;

        let wm = (d_theta / 2.0).cos(); // 重み係数

        let mut ctrl_pts_grid = vec![Vec::with_capacity(num_v); num_u];

        for (i, cp) in curve.control_points.iter().enumerate() {
            let p = cp.point;
            // 軸への直交射影点
            let v_p = p - axis_origin;
            let proj_len = v_p.dot(&axis_dir);
            let p_center = axis_origin + axis_dir * proj_len;
            let v_radial = p - p_center;
            let radius = v_radial.norm();

            if radius < 1e-12 {
                // 軸上の特異点。位置は回転で動かないが、重みは他の行と同じ
                // 円弧パターン (1, cos(dtheta/2), 1, ...) を保たなければ
                // テンソル積の分母が分離できなくなり、曲面全体が歪む。
                for column in 0..num_v {
                    let arc_weight = if column % 2 == 1 { wm } else { 1.0 };
                    ctrl_pts_grid[i].push(ControlPoint3::new(p, cp.weight * arc_weight));
                }
                continue;
            }

            let x_axis = v_radial / radius;
            let y_axis = axis_dir.cross(&x_axis);

            let mut theta: f64 = 0.0;
            for seg in 0..num_segments {
                let p_start = p_center + (x_axis * theta.cos() + y_axis * theta.sin()) * radius;
                let theta_mid = theta + d_theta / 2.0;
                let p_mid = p_center
                    + (x_axis * theta_mid.cos() + y_axis * theta_mid.sin()) * (radius / wm);
                let theta_end = theta + d_theta;
                let p_end =
                    p_center + (x_axis * theta_end.cos() + y_axis * theta_end.sin()) * radius;

                if seg == 0 {
                    ctrl_pts_grid[i].push(ControlPoint3::new(p_start, cp.weight));
                }
                ctrl_pts_grid[i].push(ControlPoint3::new(p_mid, cp.weight * wm));
                ctrl_pts_grid[i].push(ControlPoint3::new(p_end, cp.weight));

                theta = theta_end;
            }
        }

        // V方向の結び目ベクトル（4セグメント円弧用: [0,0,0, 0.25,0.25, 0.5,0.5, 0.75,0.75, 1,1,1]）
        let mut knots_v = vec![0.0, 0.0, 0.0];
        for s in 1..num_segments {
            let val = s as f64 / num_segments as f64;
            knots_v.push(val);
            knots_v.push(val);
        }
        knots_v.extend_from_slice(&[1.0, 1.0, 1.0]);

        let knots_u = curve.knots.clone();
        let knot_vec_v = KnotVector::new(knots_v);

        NurbsSurface3::new(degree_u, degree_v, ctrl_pts_grid, knots_u, knot_vec_v)
    }

    /// 単一セグメント（角度 d_theta <= PI/2）に対するプロファイル曲線の正確な有理2次NURBS回転曲面
    pub fn revolve_curve_segment(
        curve: &NurbsCurve3,
        axis_origin: Point3,
        axis_dir: Vec3,
        d_theta: f64,
        _tol: &Tolerance,
    ) -> Result<NurbsSurface3, String> {
        let axis_dir = axis_dir
            .try_normalize_safe(1e-12)
            .ok_or("Axis direction is zero")?;
        let num_u = curve.control_points.len();
        let degree_u = curve.degree;
        let degree_v = 2;
        let wm = (d_theta / 2.0).cos();

        let mut ctrl_pts_grid = vec![Vec::with_capacity(3); num_u];

        for (i, cp) in curve.control_points.iter().enumerate() {
            let p = cp.point;
            let v_p = p - axis_origin;
            let proj_len = v_p.dot(&axis_dir);
            let p_center = axis_origin + axis_dir * proj_len;
            let v_radial = p - p_center;
            let radius = v_radial.norm();

            if radius < 1e-12 {
                ctrl_pts_grid[i].push(ControlPoint3::new(p, cp.weight));
                ctrl_pts_grid[i].push(ControlPoint3::new(p, cp.weight * wm));
                ctrl_pts_grid[i].push(ControlPoint3::new(p, cp.weight));
            } else {
                let x_axis = v_radial / radius;
                let y_axis = axis_dir.cross(&x_axis);

                let p0 = p;
                let p_mid = p_center
                    + (x_axis * (d_theta / 2.0).cos() + y_axis * (d_theta / 2.0).sin())
                        * (radius / wm);
                let p1 = p_center + (x_axis * d_theta.cos() + y_axis * d_theta.sin()) * radius;

                ctrl_pts_grid[i].push(ControlPoint3::new(p0, cp.weight));
                ctrl_pts_grid[i].push(ControlPoint3::new(p_mid, cp.weight * wm));
                ctrl_pts_grid[i].push(ControlPoint3::new(p1, cp.weight));
            }
        }

        let knots_u = curve.knots.clone();
        let knots_v = KnotVector::clamped_uniform(3, degree_v);
        NurbsSurface3::new(degree_u, degree_v, ctrl_pts_grid, knots_u, knots_v)
    }

    /// 閉断面ワイヤを軸まわりに360度回転させ、完全閉B-Repソリッド（Solid）を構築
    pub fn revolve_wire_solid(
        wire: &zenith_topo::Wire,
        axis_origin: Point3,
        axis_dir: Vec3,
        tol: &Tolerance,
    ) -> Result<zenith_topo::Solid, String> {
        if !wire.is_closed(tol) {
            return Err("Revolve solid requires a closed wire".to_string());
        }
        // 4-998（既定オン、`ZENITH_REVOLVE_ORIENT=0` で切る）: 一周の組み立ては、輪郭の
        // 法線が回る向きと逆のときに外向きの面になる。逆でなければ輪郭を逆に回る。
        if let Some(err) = profile_crosses_axis(wire, axis_origin, axis_dir, tol) {
            return Err(err);
        }
        let flipped;
        let wire = match oriented_profile(wire, axis_origin, axis_dir, false) {
            Some(w) => { flipped = w; &flipped }
            None => wire,
        };
        let num_edges = wire.edges.len();
        if num_edges < 3 {
            return Err("Revolve solid requires at least 3 edges".to_string());
        }

        let axis_dir = axis_dir
            .try_normalize_safe(1e-12)
            .ok_or("Axis direction is zero")?;

        // 4セグメント（90度ごと）で360度全周回転
        let num_segments = 4;
        let d_theta = std::f64::consts::TAU / num_segments as f64; // PI/2
        let wm = (d_theta / 2.0).cos();

        // 1. 各頂点の4セグメント回転位置（0, 90, 180, 270, 360度）の頂点マトリクスを生成
        // vertices[seg_idx][vertex_idx]
        let mut rotated_vertices: Vec<Vec<zenith_topo::Vertex>> =
            Vec::with_capacity(num_segments + 1);

        for seg in 0..=num_segments {
            let theta = seg as f64 * d_theta;
            let mut v_row = Vec::with_capacity(num_edges);
            for oe in &wire.edges {
                let p = oe.start_vertex().point;
                let v_p = p - axis_origin;
                let proj_len = v_p.dot(&axis_dir);
                let p_center = axis_origin + axis_dir * proj_len;
                let v_radial = p - p_center;
                let radius = v_radial.norm();

                let rot_p = if radius < 1e-12 {
                    p
                } else {
                    let x_axis = v_radial / radius;
                    let y_axis = axis_dir.cross(&x_axis);
                    p_center + (x_axis * theta.cos() + y_axis * theta.sin()) * radius
                };
                v_row.push(zenith_topo::Vertex::new(rot_p, tol.linear));
            }
            rotated_vertices.push(v_row);
        }
        // 4-1000（既定オン、`ZENITH_REVOLVE_ON_AXIS=0` で切る）: 軸の上の頂点は回しても
        // 動かないので、全部の段で同じ頂点を使う（円錐の頂点と同じ扱い）。
        let on_axis_port = revolve_on_axis_enabled();
        let on_axis: Vec<bool> = wire
            .edges
            .iter()
            .map(|oe| {
                let v_p = oe.start_vertex().point - axis_origin;
                (v_p - axis_dir * v_p.dot(&axis_dir)).norm() < 1e-9
            })
            .collect();
        if on_axis_port {
            for seg in 1..=num_segments {
                for i in 0..num_edges {
                    if on_axis[i] {
                        rotated_vertices[seg][i] = rotated_vertices[0][i].clone();
                    }
                }
            }
        }

        // 2. 各セグメント（0..4）における各プロファイルエッジを生成
        // profile_edges[seg_idx][edge_idx]
        let mut profile_edges: Vec<Vec<zenith_topo::Edge>> = Vec::with_capacity(num_segments + 1);

        for seg in 0..=num_segments {
            let theta = seg as f64 * d_theta;
            let mut seg_edges = Vec::with_capacity(num_edges);

            for i in 0..num_edges {
                let next_i = (i + 1) % num_edges;
                let v_start = rotated_vertices[seg][i].clone();
                let v_end = rotated_vertices[seg][next_i].clone();

                let orig_edge = &wire.edges[i].edge;
                let mut rot_cps = Vec::with_capacity(orig_edge.curve.control_points.len());
                for cp in &orig_edge.curve.control_points {
                    let p = cp.point;
                    let v_p = p - axis_origin;
                    let proj_len = v_p.dot(&axis_dir);
                    let p_center = axis_origin + axis_dir * proj_len;
                    let v_radial = p - p_center;
                    let radius = v_radial.norm();
                    let rot_p = if radius < 1e-12 {
                        p
                    } else {
                        let x_axis = v_radial / radius;
                        let y_axis = axis_dir.cross(&x_axis);
                        p_center + (x_axis * theta.cos() + y_axis * theta.sin()) * radius
                    };
                    rot_cps.push(ControlPoint3::new(rot_p, cp.weight));
                }
                let rot_curve = NurbsCurve3::new(
                    orig_edge.curve.degree,
                    rot_cps,
                    orig_edge.curve.knots.clone(),
                )?;
                let edge = zenith_topo::Edge::new(rot_curve, v_start, v_end, tol.linear);
                seg_edges.push(edge);
            }
            profile_edges.push(seg_edges);
        }

        // 3. 各セグメントにおける円弧方向エッジ（90度弧）の生成
        // arc_edges[seg_idx][vertex_idx]
        let mut arc_edges: Vec<Vec<zenith_topo::Edge>> = Vec::with_capacity(num_segments);

        for seg in 0..num_segments {
            let theta_start = seg as f64 * d_theta;
            let theta_mid = theta_start + d_theta / 2.0;
            let theta_end = theta_start + d_theta;

            let mut seg_arcs = Vec::with_capacity(num_edges);
            for i in 0..num_edges {
                let v_start = rotated_vertices[seg][i].clone();
                let v_end = if seg + 1 == num_segments {
                    rotated_vertices[0][i].clone()
                } else {
                    rotated_vertices[seg + 1][i].clone()
                };

                let p = wire.edges[i].start_vertex().point;
                let v_p = p - axis_origin;
                let proj_len = v_p.dot(&axis_dir);
                let p_center = axis_origin + axis_dir * proj_len;
                let v_radial = p - p_center;
                let radius = v_radial.norm();

                if radius < 1e-9 {
                    // 軸上特異点: 直線退化エッジ
                    let line = zenith_topo::Edge::line_between(v_start, v_end)?;
                    seg_arcs.push(line);
                } else {
                    let x_axis = v_radial / radius;
                    let y_axis = axis_dir.cross(&x_axis);

                    let p0 = p_center
                        + (x_axis * theta_start.cos() + y_axis * theta_start.sin()) * radius;
                    let p_mid = p_center
                        + (x_axis * theta_mid.cos() + y_axis * theta_mid.sin()) * (radius / wm);
                    let p1 =
                        p_center + (x_axis * theta_end.cos() + y_axis * theta_end.sin()) * radius;

                    let arc_curve = NurbsCurve3::new(
                        2,
                        vec![
                            ControlPoint3::unweighted(p0),
                            ControlPoint3::new(p_mid, wm),
                            ControlPoint3::unweighted(p1),
                        ],
                        KnotVector::clamped_uniform(3, 2),
                    )?;
                    let edge = zenith_topo::Edge::new(arc_curve, v_start, v_end, tol.linear);
                    seg_arcs.push(edge);
                }
            }
            arc_edges.push(seg_arcs);
        }

        // 4. 各セグメント $\times$ 各エッジの 90 度有理 NURBS 回転曲面 Face を生成
        let mut faces = Vec::with_capacity(num_segments * num_edges);

        for seg in 0..num_segments {
            let next_seg = (seg + 1) % num_segments;

            for i in 0..num_edges {
                let next_i = (i + 1) % num_edges;

                let left_edge = profile_edges[seg][i].clone();
                let right_edge = if next_seg == 0 {
                    profile_edges[0][i].clone()
                } else {
                    profile_edges[seg + 1][i].clone()
                };

                let bot_arc = arc_edges[seg][i].clone();
                let top_arc = arc_edges[seg][next_i].clone();
                if on_axis_port && on_axis[i] && on_axis[next_i] {
                    // 軸の上を走る稜は面を作らない（中点も軸の上のときだけ）
                    let curve = &wire.edges[i].edge.curve;
                    let (t0, t1) = curve.param_range();
                    let v_m = curve.evaluate(0.5 * (t0 + t1)) - axis_origin;
                    if (v_m - axis_dir * v_m.dot(&axis_dir)).norm() < 1e-9 {
                        continue;
                    }
                }

                // 母線方向を逆に取るぶん、ワイヤも逆に回す。
                // [Bot(arc), Right(prof), Rev(Top)(arc), Rev(Left)(prof)]
                let mut wire_edges = Vec::with_capacity(4);
                if !(on_axis_port && on_axis[i]) {
                    wire_edges.push(zenith_topo::OrientedEdge::forward(bot_arc.clone()));
                }
                wire_edges.push(zenith_topo::OrientedEdge::forward(right_edge.clone()));
                if !(on_axis_port && on_axis[next_i]) {
                    wire_edges.push(zenith_topo::OrientedEdge::reversed(top_arc.clone()));
                }
                wire_edges.push(zenith_topo::OrientedEdge::reversed(left_edge.clone()));
                let face_wire = zenith_topo::Wire::new(wire_edges);

                // 単一回転セグメント有理NURBS曲面の構築
                let curve = &left_edge.curve;
                let mut surf =
                    Self::revolve_curve_segment(curve, axis_origin, axis_dir, d_theta, tol)?;
                // 母線方向の行の順を逆にして du x dv を外向きにする。
                // そのままだと立体の内側を向き、面積分の符号が逆になる。
                surf.control_points.reverse();

                faces.push(zenith_topo::Face::simple(
                    zenith_topo::FaceGeometry::Nurbs(surf),
                    face_wire,
                ));
            }
        }

        let shell = zenith_topo::Shell::closed(faces);
        let report = shell.validate_closed(tol);
        if !report.is_valid() {
            return Err(format!(
                "Revolve solid validation failed: {:?}",
                report.errors
            ));
        }
        crate::validated_solid(shell)
    }

    /// 任意の回転角度（0 < angle_rad <= 2*PI）で閉断面ワイヤを軸まわりに回転させ、端面キャップ付き完全閉B-Repソリッドを構築
    pub fn revolve_wire_partial_solid(
        wire: &zenith_topo::Wire,
        axis_origin: Point3,
        axis_dir: Vec3,
        angle_rad: f64,
        tol: &Tolerance,
    ) -> Result<zenith_topo::Solid, String> {
        if angle_rad <= 1e-6 {
            return Err("Revolve angle must be positive".to_string());
        }
        if (angle_rad - std::f64::consts::TAU).abs() < 1e-5 || angle_rad >= std::f64::consts::TAU {
            return Self::revolve_wire_solid(wire, axis_origin, axis_dir, tol);
        }

        if !wire.is_closed(tol) {
            return Err("Revolve solid requires a closed wire".to_string());
        }
        // 4-998（既定オン、`ZENITH_REVOLVE_ORIENT=0` で切る）: 部分回転の組み立ては、
        // 輪郭の法線が回る向きと同じときに外向きの面になる。
        if let Some(err) = profile_crosses_axis(wire, axis_origin, axis_dir, tol) {
            return Err(err);
        }
        let flipped;
        let wire = match oriented_profile(wire, axis_origin, axis_dir, true) {
            Some(w) => { flipped = w; &flipped }
            None => wire,
        };
        let num_edges = wire.edges.len();
        if num_edges < 3 {
            return Err("Revolve solid requires at least 3 edges".to_string());
        }

        let axis_dir = axis_dir
            .try_normalize_safe(1e-12)
            .ok_or("Axis direction is zero")?;

        // 90度以下になるようセグメント数を決定（1〜4）
        let num_segments = ((angle_rad / (std::f64::consts::FRAC_PI_2)).ceil() as usize).max(1);
        let d_theta = angle_rad / num_segments as f64;
        let wm = (d_theta / 2.0).cos();

        // 1. 各頂点の各セグメント回転位置の頂点マトリクス
        let mut rotated_vertices: Vec<Vec<zenith_topo::Vertex>> =
            Vec::with_capacity(num_segments + 1);

        for seg in 0..=num_segments {
            let theta = seg as f64 * d_theta;
            let mut v_row = Vec::with_capacity(num_edges);
            for oe in &wire.edges {
                let p = oe.start_vertex().point;
                let v_p = p - axis_origin;
                let proj_len = v_p.dot(&axis_dir);
                let p_center = axis_origin + axis_dir * proj_len;
                let v_radial = p - p_center;
                let radius = v_radial.norm();

                let rot_p = if radius < 1e-12 {
                    p
                } else {
                    let x_axis = v_radial / radius;
                    let y_axis = axis_dir.cross(&x_axis);
                    p_center + (x_axis * theta.cos() + y_axis * theta.sin()) * radius
                };
                v_row.push(zenith_topo::Vertex::new(rot_p, tol.linear));
            }
            rotated_vertices.push(v_row);
        }
        // 4-1000: 軸の上の頂点は全部の段で同じ頂点を使う（一周と同じ）
        let on_axis_port = revolve_on_axis_enabled();
        let on_axis: Vec<bool> = wire
            .edges
            .iter()
            .map(|oe| {
                let v_p = oe.start_vertex().point - axis_origin;
                (v_p - axis_dir * v_p.dot(&axis_dir)).norm() < 1e-9
            })
            .collect();
        if on_axis_port {
            for seg in 1..rotated_vertices.len() {
                for i in 0..num_edges {
                    if on_axis[i] {
                        rotated_vertices[seg][i] = rotated_vertices[0][i].clone();
                    }
                }
            }
        }

        // 2. 各セグメント（0..=num_segments）におけるプロファイルエッジ群
        let mut profile_edges: Vec<Vec<zenith_topo::Edge>> = Vec::with_capacity(num_segments + 1);

        for seg in 0..=num_segments {
            let theta = seg as f64 * d_theta;
            let mut seg_edges = Vec::with_capacity(num_edges);

            for i in 0..num_edges {
                let next_i = (i + 1) % num_edges;
                let v_start = rotated_vertices[seg][i].clone();
                let v_end = rotated_vertices[seg][next_i].clone();

                let orig_edge = &wire.edges[i].edge;
                let mut rot_cps = Vec::with_capacity(orig_edge.curve.control_points.len());
                for cp in &orig_edge.curve.control_points {
                    let p = cp.point;
                    let v_p = p - axis_origin;
                    let proj_len = v_p.dot(&axis_dir);
                    let p_center = axis_origin + axis_dir * proj_len;
                    let v_radial = p - p_center;
                    let radius = v_radial.norm();
                    let rot_p = if radius < 1e-12 {
                        p
                    } else {
                        let x_axis = v_radial / radius;
                        let y_axis = axis_dir.cross(&x_axis);
                        p_center + (x_axis * theta.cos() + y_axis * theta.sin()) * radius
                    };
                    rot_cps.push(ControlPoint3::new(rot_p, cp.weight));
                }
                let rot_curve = NurbsCurve3::new(
                    orig_edge.curve.degree,
                    rot_cps,
                    orig_edge.curve.knots.clone(),
                )?;
                let edge = zenith_topo::Edge::new(rot_curve, v_start, v_end, tol.linear);
                seg_edges.push(edge);
            }
            profile_edges.push(seg_edges);
        }

        // 3. 各セグメントにおける円弧方向エッジの生成
        let mut arc_edges: Vec<Vec<zenith_topo::Edge>> = Vec::with_capacity(num_segments);

        for seg in 0..num_segments {
            let theta_start = seg as f64 * d_theta;
            let theta_mid = theta_start + d_theta / 2.0;
            let theta_end = theta_start + d_theta;

            let mut seg_arcs = Vec::with_capacity(num_edges);
            for i in 0..num_edges {
                let v_start = rotated_vertices[seg][i].clone();
                let v_end = rotated_vertices[seg + 1][i].clone();

                let p = wire.edges[i].start_vertex().point;
                let v_p = p - axis_origin;
                let proj_len = v_p.dot(&axis_dir);
                let p_center = axis_origin + axis_dir * proj_len;
                let v_radial = p - p_center;
                let radius = v_radial.norm();

                if radius < 1e-9 {
                    let line = zenith_topo::Edge::line_between(v_start, v_end)?;
                    seg_arcs.push(line);
                } else {
                    let x_axis = v_radial / radius;
                    let y_axis = axis_dir.cross(&x_axis);

                    let p0 = p_center
                        + (x_axis * theta_start.cos() + y_axis * theta_start.sin()) * radius;
                    let p_mid = p_center
                        + (x_axis * theta_mid.cos() + y_axis * theta_mid.sin()) * (radius / wm);
                    let p1 =
                        p_center + (x_axis * theta_end.cos() + y_axis * theta_end.sin()) * radius;

                    let arc_curve = NurbsCurve3::new(
                        2,
                        vec![
                            ControlPoint3::unweighted(p0),
                            ControlPoint3::new(p_mid, wm),
                            ControlPoint3::unweighted(p1),
                        ],
                        KnotVector::clamped_uniform(3, 2),
                    )?;
                    let edge = zenith_topo::Edge::new(arc_curve, v_start, v_end, tol.linear);
                    seg_arcs.push(edge);
                }
            }
            arc_edges.push(seg_arcs);
        }

        // 4-1000: 軸の上を走る稜（両端と中点が軸の上）は、全部の段で同じ稜を
        // 使い、側面を作らない。始点と終点の蓋がこの 1 本を共有する。
        let mut along_axis = vec![false; num_edges];
        if on_axis_port {
            for i in 0..num_edges {
                if on_axis[i] && on_axis[(i + 1) % num_edges] {
                    let curve = &wire.edges[i].edge.curve;
                    let (t0, t1) = curve.param_range();
                    let v_m = curve.evaluate(0.5 * (t0 + t1)) - axis_origin;
                    if (v_m - axis_dir * v_m.dot(&axis_dir)).norm() < 1e-9 {
                        along_axis[i] = true;
                        for seg in 1..profile_edges.len() {
                            profile_edges[seg][i] = profile_edges[0][i].clone();
                        }
                    }
                }
            }
        }

        // 4. 側面Face群の生成
        let mut faces = Vec::with_capacity(num_segments * num_edges + 2);

        for seg in 0..num_segments {
            for i in 0..num_edges {
                let next_i = (i + 1) % num_edges;

                let left_edge = profile_edges[seg][i].clone();
                let right_edge = profile_edges[seg + 1][i].clone();
                let bot_arc = arc_edges[seg][i].clone();
                let top_arc = arc_edges[seg][next_i].clone();
                if along_axis[i] {
                    continue;
                }

                let mut wire_edges = Vec::with_capacity(4);
                wire_edges.push(zenith_topo::OrientedEdge::forward(left_edge.clone()));
                if !(on_axis_port && on_axis[next_i]) {
                    wire_edges.push(zenith_topo::OrientedEdge::forward(top_arc.clone()));
                }
                wire_edges.push(zenith_topo::OrientedEdge::reversed(right_edge.clone()));
                if !(on_axis_port && on_axis[i]) {
                    wire_edges.push(zenith_topo::OrientedEdge::reversed(bot_arc.clone()));
                }
                let face_wire = zenith_topo::Wire::new(wire_edges);

                let curve = &left_edge.curve;
                let surf = Self::revolve_curve_segment(curve, axis_origin, axis_dir, d_theta, tol)?;
                faces.push(zenith_topo::Face::simple(
                    zenith_topo::FaceGeometry::Nurbs(surf),
                    face_wire,
                ));
            }
        }

        // 5. 始点断面キャップFace（theta = 0）: ワイヤ逆順共有、外向き法線
        let mut start_raw_edges = Vec::with_capacity(num_edges);
        for i in 0..num_edges {
            start_raw_edges.push(zenith_topo::OrientedEdge::forward(
                profile_edges[0][i].clone(),
            ));
        }
        let start_raw_wire = zenith_topo::Wire::new(start_raw_edges);
        let start_face = create_cap_face(&start_raw_wire, true, tol)?;
        faces.push(start_face);

        // 6. 終点断面キャップFace（theta = angle_rad）: ワイヤ正順共有、外向き法線
        let mut end_raw_edges = Vec::with_capacity(num_edges);
        for i in 0..num_edges {
            end_raw_edges.push(zenith_topo::OrientedEdge::forward(
                profile_edges[num_segments][i].clone(),
            ));
        }
        let end_raw_wire = zenith_topo::Wire::new(end_raw_edges);
        let end_face = create_cap_face(&end_raw_wire, false, tol)?;
        faces.push(end_face);

        let shell = zenith_topo::Shell::closed(faces);
        let report = shell.validate_closed(tol);
        if !report.is_valid() {
            return Err(format!(
                "Partial revolve solid validation failed: {:?}",
                report.errors
            ));
        }
        crate::validated_solid(shell)
    }
}

/// 閉じた平坦ワイヤから端面キャップFaceを生成（is_bottom: true の場合は反転して逆向き外向き法線にする）
fn create_cap_face(
    wire: &zenith_topo::Wire,
    is_bottom: bool,
    _tol: &Tolerance,
) -> Result<zenith_topo::Face, String> {
    let pts: Vec<Point3> = wire
        .edges
        .iter()
        .map(|oe| oe.start_vertex().point)
        .collect();
    let n_pts = pts.len();
    if n_pts < 3 {
        return Err("Cap wire has fewer than 3 vertices".to_string());
    }

    let mut normal = Vec3::zeros();
    for i in 0..n_pts {
        let curr = pts[i];
        let next = pts[(i + 1) % n_pts];
        normal.x += (curr.y - next.y) * (curr.z + next.z);
        normal.y += (curr.z - next.z) * (curr.x + next.x);
        normal.z += (curr.x - next.x) * (curr.y + next.y);
    }

    let norm_len = normal.norm();
    let base_normal = if norm_len > 1e-9 {
        normal / norm_len
    } else {
        Vec3::new(0.0, 0.0, 1.0)
    };

    let normal = if is_bottom { -base_normal } else { base_normal };

    let p0 = pts[0];
    let arb = if normal.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let u_axis = normal.cross(&arb).normalize();
    let v_axis = normal.cross(&u_axis).normalize();

    let plane =
        zenith_geom::PlaneSurface3::new(p0, u_axis, v_axis).ok_or("Failed to create cap plane")?;

    let cap_wire = if is_bottom {
        let mut rev_edges = Vec::with_capacity(n_pts);
        for oe in wire.edges.iter().rev() {
            rev_edges.push(zenith_topo::OrientedEdge::new(
                oe.edge.clone(),
                oe.orientation.reversed(),
            ));
        }
        zenith_topo::Wire::new(rev_edges)
    } else {
        wire.clone()
    };

    Ok(zenith_topo::Face::simple(
        zenith_topo::FaceGeometry::Plane(plane),
        cap_wire,
    ))
}

fn revolve_orient_enabled() -> bool {
    std::env::var("ZENITH_REVOLVE_ORIENT").map_or(true, |v| v != "0")
}

/// 組み立てが外向きの面になる回りの輪郭を返す（向きがもう合っていれば None）。
/// `along` が真なら、輪郭の法線が回る向き（軸 × 半径）と同じ向きを望む。
fn oriented_profile(
    wire: &zenith_topo::Wire,
    axis_origin: Point3,
    axis_dir: Vec3,
    along: bool,
) -> Option<zenith_topo::Wire> {
    if !revolve_orient_enabled() {
        return None;
    }
    let axis = axis_dir.try_normalize_safe(1e-12)?;
    let mut points = Vec::new();
    for oriented in &wire.edges {
        let (t0, t1) = oriented.edge.curve.param_range();
        let forward = oriented.orientation == zenith_topo::Orientation::Forward;
        for k in 0..8 {
            let f = f64::from(k) / 8.0;
            let t = if forward { t0 + (t1 - t0) * f } else { t1 - (t1 - t0) * f };
            points.push(oriented.edge.curve.evaluate(t));
        }
    }
    let mut normal = Vec3::zeros();
    for i in 0..points.len() {
        let (c, n) = (points[i], points[(i + 1) % points.len()]);
        normal.x += (c.y - n.y) * (c.z + n.z);
        normal.y += (c.z - n.z) * (c.x + n.x);
        normal.z += (c.x - n.x) * (c.y + n.y);
    }
    let centroid = points.iter().fold(Vec3::zeros(), |acc, p| acc + p.coords) / points.len() as f64;
    let offset = Point3::from(centroid) - axis_origin;
    let radial = offset - axis * offset.dot(&axis);
    let sweep = axis.cross(&radial);
    let sign = normal.dot(&sweep);
    if sign == 0.0 || (sign > 0.0) == along {
        return None;
    }
    let edges = wire
        .edges
        .iter()
        .rev()
        .map(|oriented| {
            let edge = &oriented.edge;
            let mut rebuilt = if oriented.orientation == zenith_topo::Orientation::Forward {
                zenith_topo::Edge::new(edge.curve.reversed(), edge.end_vertex.clone(), edge.start_vertex.clone(), edge.tolerance)
            } else {
                zenith_topo::Edge::new(edge.curve.clone(), edge.start_vertex.clone(), edge.end_vertex.clone(), edge.tolerance)
            };
            rebuilt.id = edge.id;
            zenith_topo::OrientedEdge::forward(rebuilt)
        })
        .collect();
    Some(zenith_topo::Wire::new(edges))
}

fn revolve_axis_check_enabled() -> bool {
    std::env::var("ZENITH_REVOLVE_AXIS_CHECK").map_or(true, |v| v != "0")
}

/// 4-999（既定オン、`ZENITH_REVOLVE_AXIS_CHECK=0` で切る）: 輪郭が軸をまたぐと、回した
/// 立体は自分と交わる。輪郭は軸を含む平面にあるので、その平面の中で軸に
/// 垂直な向き `side`（軸からいちばん遠い頂点の側）に測った符号付きの距離
/// `f(p) = (p − o)·side` の最小を稜ごとに**厳密に**求め、軸の向こう側へ公差を
/// 超えて出れば断る。`f` は p について一次なので:
/// - 直線（次数 1）: 最小は制御点（折れ線の頂点）のどれか。
/// - 円弧（次数 2・制御点 3・1 区間の有理 2 次で、重みが円の条件を満たすもの）:
///   最小は両端か、円の上で `f` が最小になる点 `c − r·u`（`u` は `side` を円の
///   平面に落として正規化したもの）がその弧の上にあるならその点。
/// - それ以外の曲線は判定できないので断る（標本では測らない。4-854/4-855）。
fn profile_crosses_axis(
    wire: &zenith_topo::Wire,
    axis_origin: Point3,
    axis_dir: Vec3,
    tol: &Tolerance,
) -> Option<String> {
    if !revolve_axis_check_enabled() {
        return None;
    }
    let axis = axis_dir.try_normalize_safe(1e-12)?;
    let radial = |p: &Point3| {
        let v = p - axis_origin;
        v - axis * v.dot(&axis)
    };
    let side = wire
        .edges
        .iter()
        .map(|oe| radial(&oe.start_vertex().point))
        .max_by(|a, b| a.norm().total_cmp(&b.norm()))?
        .try_normalize_safe(1e-12)?;
    let f = |p: &Point3| (p - axis_origin).dot(&side);
    let mut worst = f64::INFINITY;
    for (index, oriented) in wire.edges.iter().enumerate() {
        match edge_min_along(&oriented.edge.curve, &side, &f) {
            Ok(value) => worst = worst.min(value),
            Err(why) => {
                return Some(format!(
                    "Revolve axis check cannot measure edge {index} of the profile exactly ({why}); only lines and circular arcs are supported"
                ))
            }
        }
    }
    if worst < -tol.linear {
        return Some(format!(
            "Revolve profile crosses the axis (reaches {:.6} past it); the swept solid would intersect itself",
            -worst
        ));
    }
    None
}

/// 曲線の上の一次関数 `f` の最小（直線と円弧だけ、厳密）。
fn edge_min_along(curve: &NurbsCurve3, side: &Vec3, f: &dyn Fn(&Point3) -> f64) -> Result<f64, String> {
    let cps = &curve.control_points;
    if curve.degree == 1 {
        return Ok(cps.iter().map(|cp| f(&cp.point)).fold(f64::INFINITY, f64::min));
    }
    if curve.degree != 2 || cps.len() != 3 {
        return Err(format!("degree {} with {} control points", curve.degree, cps.len()));
    }
    let (p0, p1, p2) = (cps[0].point, cps[1].point, cps[2].point);
    let (w0, w1, w2) = (cps[0].weight, cps[1].weight, cps[2].weight);
    // 端の重みを 1 にそろえた中の重み（有理 2 次の標準形）
    let w = w1 / (w0 * w2).sqrt();
    let chord_mid = Point3::from((p0.coords + p2.coords) * 0.5);
    let leg = (p1 - p0).norm();
    let leg2 = (p1 - p2).norm();
    let half_chord = (p0 - chord_mid).norm();
    let depth = (p1 - chord_mid).norm();
    let ends = f(&p0).min(f(&p2));
    if leg <= 0.0 || depth <= 0.0 || (leg - leg2).abs() > 1e-9 * leg {
        return Err("not a symmetric conic arc".to_string());
    }
    // 円弧なら w = cos(半角) = 半弦 / 脚
    if (w - half_chord / leg).abs() > 1e-9 {
        return Err(format!("conic arc that is not circular (weight {w:.12})"));
    }
    let to_center = (chord_mid - p1) / depth;
    let center = p1 + to_center * (leg * leg / depth);
    let radius = (center - p0).norm();
    let normal = (p0 - p1).cross(&(p2 - p1));
    let normal = match normal.try_normalize_safe(1e-12) {
        Some(n) => n,
        None => return Ok(ends),
    };
    let in_plane = side - normal * side.dot(&normal);
    let u = match in_plane.try_normalize_safe(1e-12) {
        Some(u) => u,
        None => return Ok(ends), // 弧の平面が side に垂直: f は弧の上で一定
    };
    let lowest = center - u * radius;
    // 1 区間の円弧は半周未満なので、弦について中の制御点と同じ側なら弧の上
    if (lowest - chord_mid).dot(&(p1 - chord_mid)) > 0.0 {
        Ok(ends.min(f(&lowest)))
    } else {
        Ok(ends)
    }
}

fn revolve_on_axis_enabled() -> bool {
    std::env::var("ZENITH_REVOLVE_ON_AXIS").map_or(true, |v| v != "0")
}
