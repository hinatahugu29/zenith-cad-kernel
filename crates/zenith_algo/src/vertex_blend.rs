//! 頂点の面取り（4-994、既定オン、`ZENITH_VERTEX_CHAMFER=0` で切る）。
//!
//! 稜を 1 本ずつ面取りする `EdgeBlender` では、同じ距離の面取りが角で出会う形
//! （いちばんよくある使い方）は作れなかった（4-990）。2 本目の端が 1 本目の面取りの
//! 縁にちょうど届き、3 本目の端には面が 2 枚当たる。
//!
//! ここは、平面だけが集まる凸の角で、角に集まる稜すべてを同じ距離 `d` で一度に
//! 面取りする。平面 2 枚に挟まれた直線の稜の等距離の面取りは、「稜を含む向きで、
//! 両面を稜から `d` 退いた 2 本の線を通る平面」で立体を切り落とすことと同じ。
//! だから角の面取りは、稜ごとの平面で順に切り落とせばよく、面取りの面どうしは
//! 留め継ぎ（マイター）の稜で出会う。切り落としは平面の半空間との共通部分なので、
//! 順番によらず同じ形になる。
//!
//! 切り落としが触る面は平面、切られる稜は直線に限る。切り落としで消える頂点は、
//! 角の頂点・その稜のもう一方の端・前の切り落としが作った頂点に限る。切り口が
//! 1 つの輪にならないなど、これに外れる形は近い別の形を返さずに断る。

use std::collections::BTreeMap;

use zenith_geom::PlaneSurface3;
use zenith_math::{Point3, Tolerance, Vec3};
use zenith_topo::{Edge, Face, FaceGeometry, Orientation, OrientedEdge, Shell, Solid, Vertex, Wire};

/// 既定オフの口（4-994）
pub fn vertex_chamfer_enabled() -> bool {
    std::env::var("ZENITH_VERTEX_CHAMFER").map_or(true, |v| v != "0")
}

fn outward_normal(face: &Face) -> Option<Vec3> {
    match &face.geometry {
        FaceGeometry::Plane(plane) => Some(match face.orientation {
            Orientation::Forward => plane.normal,
            Orientation::Reversed => -plane.normal,
        }),
        _ => None,
    }
}

fn wires(face: &Face) -> impl Iterator<Item = &Wire> {
    std::iter::once(&face.outer_wire).chain(face.inner_wires.iter())
}

fn is_straight(edge: &Edge) -> bool {
    let a = edge.start_vertex.point;
    let b = edge.end_vertex.point;
    let span = b - a;
    let length = span.norm();
    if length <= 1e-12 {
        return false;
    }
    let dir = span / length;
    edge.curve.control_points.iter().all(|c| {
        let w = c.point - a;
        c.weight > 0.0 && (w - dir * w.dot(&dir)).norm() <= 1e-9 * length.max(1.0)
    })
}

fn edge_mid(edge: &Edge) -> Point3 {
    let (t0, t1) = edge.curve.param_range();
    edge.curve.evaluate(0.5 * (t0 + t1))
}

/// 面ごとに別の ID を持つ同じ稜（剛体変換のあとなど）を、1 つの ID にまとめる。
/// 渡された ID の写しも返す。
fn share_edge_ids(solid: &Solid) -> (Solid, BTreeMap<u64, u64>) {
    let mut canon: Vec<Edge> = Vec::new();
    let mut map: BTreeMap<u64, u64> = BTreeMap::new();
    let mut faces = solid.outer_shell.faces.clone();
    for face in faces.iter_mut() {
        let mut flips: BTreeMap<u64, (u64, bool)> = BTreeMap::new();
        let mut fix = |wire: &mut Wire| {
            for o in wire.edges.iter_mut() {
                let e = &o.edge;
                let found = canon.iter().find_map(|c| {
                    let same = (c.start_vertex.point - e.start_vertex.point).norm() <= 1e-9
                        && (c.end_vertex.point - e.end_vertex.point).norm() <= 1e-9;
                    let flip = (c.start_vertex.point - e.end_vertex.point).norm() <= 1e-9
                        && (c.end_vertex.point - e.start_vertex.point).norm() <= 1e-9;
                    ((same || flip) && (edge_mid(c) - edge_mid(e)).norm() <= 1e-9).then(|| (c.clone(), flip))
                });
                match found {
                    Some((c, flip)) if c.id != e.id => {
                        map.insert(e.id, c.id);
                        flips.insert(e.id, (c.id, flip));
                        o.edge = c;
                        if flip {
                            o.orientation = o.orientation.reversed();
                        }
                    }
                    Some(_) => {}
                    None => {
                        map.insert(e.id, e.id);
                        canon.push(e.clone());
                    }
                }
            }
        };
        fix(&mut face.outer_wire);
        for w in face.inner_wires.iter_mut() {
            fix(w);
        }
        if let Some(pc) = face.pcurves.as_mut() {
            for seg in std::iter::once(&mut pc.outer_loop).chain(pc.inner_loops.iter_mut()).flat_map(|l| l.segments.iter_mut()) {
                if let Some((id, flip)) = flips.get(&seg.edge_id) {
                    seg.edge_id = *id;
                    if *flip {
                        seg.orientation = seg.orientation.reversed();
                    }
                }
            }
        }
    }
    let mut out = solid.clone();
    out.outer_shell.faces = faces;
    (out, map)
}

/// 曲面の、面のトリムの範囲（p-curve の制御点の外接箱）に切り詰めた制御点が、
/// どれも切り口の手前にあるか。
fn trimmed_surface_clear(face: &Face, surface: &zenith_geom::NurbsSurface3, s: &dyn Fn(Point3) -> f64) -> bool {
    let Some(pc) = &face.pcurves else { return false };
    let (mut u_lo, mut u_hi, mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for seg in std::iter::once(&pc.outer_loop).chain(pc.inner_loops.iter()).flat_map(|l| l.segments.iter()) {
        for c in &seg.curve.control_points {
            if c.weight <= 0.0 {
                return false;
            }
            u_lo = u_lo.min(c.point.x);
            u_hi = u_hi.max(c.point.x);
            v_lo = v_lo.min(c.point.y);
            v_hi = v_hi.max(c.point.y);
        }
    }
    let ((u0, u1), (v0, v1)) = surface.param_range();
    let mut sub = surface.clone();
    let margin = 1e-9;
    if u_lo > u0 + margin && u_lo < u1 - margin {
        match sub.split_u(u_lo) { Some((_, b)) => sub = b, None => return false }
    }
    if u_hi < u1 - margin && u_hi > u0 + margin {
        match sub.split_u(u_hi) { Some((a, _)) => sub = a, None => return false }
    }
    if v_lo > v0 + margin && v_lo < v1 - margin {
        match sub.split_v(v_lo) { Some((_, b)) => sub = b, None => return false }
    }
    if v_hi < v1 - margin && v_hi > v0 + margin {
        match sub.split_v(v_hi) { Some((a, _)) => sub = a, None => return false }
    }
    sub.control_points.iter().flatten().all(|c| c.weight > 0.0 && s(c.point) <= 0.0)
}

/// 角の面取りを施す。`edge_ids` は角の頂点に集まる稜すべて（3 本）。
pub fn chamfer_vertex(solid: &Solid, edge_ids: &[u64], distance: f64) -> Result<Solid, String> {
    if !vertex_chamfer_enabled() {
        return Err("Vertex chamfer is off (ZENITH_VERTEX_CHAMFER=0 turned it off)".into());
    }
    if !(distance > 0.0) || !distance.is_finite() {
        return Err(format!("Chamfer distance must be positive, got {distance}"));
    }
    let (shared, ids) = share_edge_ids(solid);
    let solid = &shared;
    let mut edge_ids: Vec<u64> = edge_ids.iter().map(|id| ids.get(id).copied().unwrap_or(*id)).collect();
    edge_ids.dedup();
    let mut seen = Vec::new();
    edge_ids.retain(|id| if seen.contains(id) { false } else { seen.push(*id); true });
    if edge_ids.len() != 3 {
        return Err(format!("A vertex chamfer takes the 3 edges of a corner, got {}", edge_ids.len()));
    }
    let faces = &solid.outer_shell.faces;
    let find = |id: u64| -> Option<Edge> {
        faces.iter().flat_map(wires).flat_map(|w| w.edges.iter()).find(|o| o.edge.id == id).map(|o| o.edge.clone())
    };
    let edges: Vec<Edge> = edge_ids
        .iter()
        .map(|id| find(*id).ok_or_else(|| format!("Edge {id} is not in the solid")))
        .collect::<Result<_, _>>()?;
    // 3 本が共有する頂点
    let corner = [edges[0].start_vertex.point, edges[0].end_vertex.point]
        .into_iter()
        .find(|p| edges.iter().all(|e| (e.start_vertex.point - *p).norm() <= 1e-9 || (e.end_vertex.point - *p).norm() <= 1e-9))
        .ok_or("The 3 edges do not meet at one vertex")?;
    // 角に集まる稜はちょうどこの 3 本
    let mut at_corner: Vec<u64> = Vec::new();
    for o in faces.iter().flat_map(wires).flat_map(|w| w.edges.iter()) {
        let e = &o.edge;
        if ((e.start_vertex.point - corner).norm() <= 1e-9 || (e.end_vertex.point - corner).norm() <= 1e-9)
            && !at_corner.contains(&e.id)
        {
            at_corner.push(e.id);
        }
    }
    if at_corner.len() != 3 || !edge_ids.iter().all(|id| at_corner.contains(id)) {
        return Err(format!("The corner has {} edges; a vertex chamfer here needs exactly the 3 given", at_corner.len()));
    }

    let list: Vec<(u64, f64)> = edge_ids.iter().map(|id| (*id, distance)).collect();
    cut_edges(solid, &list)
}

/// 平面に挟まれた直線の凸の稜を、稜ごとの距離で面取りする（4-994）。角で出会う稜は
/// 留め継ぎで出会う。直方体の 12 本を一度に、なども同じ道。
pub fn chamfer_edges_by_cuts(solid: &Solid, edges: &[(u64, f64)]) -> Result<Solid, String> {
    if !vertex_chamfer_enabled() {
        return Err("Vertex chamfer is off (ZENITH_VERTEX_CHAMFER=0 turned it off)".into());
    }
    let (shared, ids) = share_edge_ids(solid);
    let mut list: Vec<(u64, f64)> = Vec::new();
    for (id, d) in edges {
        if !(*d > 0.0) || !d.is_finite() {
            return Err(format!("Chamfer distance must be positive, got {d}"));
        }
        let id = ids.get(id).copied().unwrap_or(*id);
        match list.iter().find(|(i, _)| *i == id) {
            Some((_, used)) if (used - d).abs() > 1e-12 * d.max(1.0) => {
                return Err(format!("Edge {id} is given twice with different distances"));
            }
            Some(_) => {}
            None => list.push((id, *d)),
        }
    }
    cut_edges(&shared, &list)
}

fn cut_edges(solid: &Solid, list: &[(u64, f64)]) -> Result<Solid, String> {
    let faces = &solid.outer_shell.faces;
    let mut allowed: Vec<Point3> = Vec::new();
    let mut planes: Vec<(Point3, Vec3)> = Vec::new();
    for (id, distance) in list {
        let edge = faces
            .iter()
            .flat_map(wires)
            .flat_map(|w| w.edges.iter())
            .find(|o| o.edge.id == *id)
            .map(|o| o.edge.clone())
            .ok_or_else(|| format!("Edge {id} is not in the solid"))?;
        if !is_straight(&edge) {
            return Err(format!("Edge {} is not straight", edge.id));
        }
        let (p0, p1) = (edge.start_vertex.point, edge.end_vertex.point);
        allowed.push(p0);
        allowed.push(p1);
        let e = (p1 - p0).normalize();
        // 稜を使う面 2 枚と、その面の中で稜から内側へ向かう向き
        let mut sides: Vec<(Vec3, Vec3)> = Vec::new();
        for face in faces {
            for o in face.outer_wire.edges.iter() {
                if o.edge.id != edge.id {
                    continue;
                }
                let n = outward_normal(face).ok_or_else(|| format!("A face beside edge {} is not a plane", edge.id))?;
                // 外向き法線について反時計回りの輪では、内側は進む向きの左
                let along = (o.end_vertex().point - o.start_vertex().point).normalize();
                sides.push((n, n.cross(&along).normalize()));
            }
        }
        if sides.len() != 2 {
            return Err(format!("Edge {} is not shared by exactly 2 outer face boundaries", edge.id));
        }
        let ((n_a, t_a), (_, t_b)) = (sides[0], sides[1]);
        if t_b.dot(&n_a) >= -1e-9 {
            return Err(format!("Edge {} is not convex", edge.id));
        }
        let a = p0 + t_a * *distance;
        let mut m = e.cross(&(t_b - t_a)).normalize();
        if (p0 - a).dot(&m) < 0.0 {
            m = -m;
        }
        planes.push((a, m));
    }

    let mut current = solid.clone();
    for (index, (origin, normal)) in planes.iter().enumerate() {
        let (cut, created) = cut_off(&current, *origin, *normal, &allowed)
            .map_err(|err| format!("chamfer cut {index} (edge {}): {err}", list[index].0))?;
        allowed.extend(created);
        current = cut;
    }
    Ok(current)
}

#[derive(Clone)]
enum EdgeFate {
    Keep,
    Removed,
    Trimmed(Edge),
}

/// 平面 `origin`・`normal` の `normal` の側を切り落とす。切り口の平面の面を足す。
/// 消える頂点は `allowed` に限る。作った頂点を返す。
fn cut_off(solid: &Solid, origin: Point3, normal: Vec3, allowed: &[Point3]) -> Result<(Solid, Vec<Point3>), String> {
    let tol = Tolerance::default();
    let eps = 1e-9;
    let s = |p: Point3| -> f64 {
        let v = (p - origin).dot(&normal);
        if v.abs() <= eps { 0.0 } else { v }
    };
    let faces = &solid.outer_shell.faces;
    // 新しい辺の ID は立体の中の最大より上から振る（作り直した立体の ID と全体の採番が重なる）
    let mut next_id = faces.iter().flat_map(wires).flat_map(|w| w.edges.iter()).map(|o| o.edge.id).max().unwrap_or(0) + 1;
    let mut fresh = |mut edge: Edge| -> Edge {
        edge.id = next_id.max(edge.id);
        next_id = edge.id + 1;
        edge
    };
    let mut fate: BTreeMap<u64, EdgeFate> = BTreeMap::new();
    let mut created: Vec<Point3> = Vec::new();
    for o in faces.iter().flat_map(wires).flat_map(|w| w.edges.iter()) {
        let e = &o.edge;
        if fate.contains_key(&e.id) {
            continue;
        }
        let (s0, s1) = (s(e.start_vertex.point), s(e.end_vertex.point));
        for (p, v) in [(e.start_vertex.point, s0), (e.end_vertex.point, s1)] {
            if v > 0.0 && !allowed.iter().any(|q| (*q - p).norm() <= 1e-9) {
                return Err(format!("the cut would remove a vertex at {p:?} away from the corner"));
            }
        }
        let f = if s0 <= 0.0 && s1 <= 0.0 {
            // 残る稜。直線でなければ、曲線が切り口を越えないことを制御点で確かめる
            if !is_straight(e) && e.curve.control_points.iter().any(|c| s(c.point) > 0.0 || c.weight <= 0.0) {
                return Err(format!("curved edge {} may reach past the cut", e.id));
            }
            EdgeFate::Keep
        } else if s0 >= 0.0 && s1 >= 0.0 {
            EdgeFate::Removed
        } else {
            if !is_straight(e) {
                return Err(format!("edge {} crosses the cut but is not straight", e.id));
            }
            let (a, b) = (e.start_vertex.point, e.end_vertex.point);
            let t = s0 / (s0 - s1);
            let q = Vertex::from_point(a + (b - a) * t);
            created.push(q.point);
            let (start, end) = if s0 < 0.0 { (e.start_vertex.clone(), q) } else { (q, e.end_vertex.clone()) };
            let mut trimmed = Edge::line_between(start, end)?;
            trimmed.id = e.id;
            trimmed.tolerance = e.tolerance;
            EdgeFate::Trimmed(trimmed)
        };
        fate.insert(e.id, f);
    }

    let mut new_faces: Vec<Face> = Vec::new();
    for face in faces {
        let points: Vec<f64> = wires(face).flat_map(|w| w.edges.iter()).map(|o| s(o.start_vertex().point)).collect();
        let kept = points.iter().any(|v| *v < 0.0);
        let removed = points.iter().any(|v| *v > 0.0);
        if !removed {
            // 曲面は制御点が切り口を越えないこと
            if let FaceGeometry::Nurbs(surface) = &face.geometry {
                if !trimmed_surface_clear(face, surface, &s) {
                    return Err("a curved face may reach past the cut".into());
                }
            } else if !matches!(face.geometry, FaceGeometry::Plane(_)) {
                return Err("a face that is neither plane nor NURBS lies near the cut".into());
            }
            if !kept {
                return Err("a face lies in the cut plane".into());
            }
            new_faces.push(face.clone());
            continue;
        }
        if !kept {
            // 面がまるごと消えるのは、面取りが面の幅を食い切る形。断る。
            return Err("the cut would remove a whole face; the chamfer is as wide as a face".into());
        }
        let FaceGeometry::Plane(_) = &face.geometry else {
            return Err("the cut crosses a face that is not a plane".into());
        };
        let mut rebuild = |wire: &Wire, inner: bool| -> Result<Wire, String> {
            let n = wire.edges.len();
            // 残る稜の並び（向き付き）
            let mut kept_edges: Vec<Option<OrientedEdge>> = Vec::with_capacity(n);
            for o in &wire.edges {
                kept_edges.push(match &fate[&o.edge.id] {
                    EdgeFate::Keep => Some(o.clone()),
                    EdgeFate::Removed => None,
                    EdgeFate::Trimmed(t) => Some(OrientedEdge::new(t.clone(), o.orientation)),
                });
            }
            let kept: Vec<OrientedEdge> = kept_edges.into_iter().flatten().collect();
            let m = kept.len();
            // 続いていない継ぎ目が切れ目（消えたのが頂点 1 つだけでも、辺が消えていなくても出る）
            let breaks: Vec<usize> = (0..m)
                .filter(|&i| (kept[i].end_vertex().point - kept[(i + 1) % m].start_vertex().point).norm() > 1e-9)
                .collect();
            if breaks.is_empty() {
                if kept.len() != n {
                    return Err("a face lost edges but its boundary still closes".into());
                }
                return Ok(Wire::new(kept));
            }
            if inner {
                return Err("the cut reaches a hole in a face".into());
            }
            if breaks.len() > 1 {
                return Err("the cut crosses a face boundary more than twice".into());
            }
            // 切れ目の直後から回して、最後に切り口の辺で閉じる
            let first = (breaks[0] + 1) % m;
            let mut out: Vec<OrientedEdge> = (0..m).map(|k| kept[(first + k) % m].clone()).collect();
            let exit = out.last().unwrap().end_vertex().clone();
            let entry = out[0].start_vertex().clone();
            if s(exit.point) != 0.0 || s(entry.point) != 0.0 {
                return Err("a trimmed face boundary does not end on the cut".into());
            }
            out.push(OrientedEdge::forward(fresh(Edge::line_between(exit, entry)?)));
            Ok(Wire::new(out))
        };
        let outer = rebuild(&face.outer_wire, false)?;
        let mut inners = Vec::new();
        for w in &face.inner_wires {
            inners.push(rebuild(w, true)?);
        }
        new_faces.push(Face::new(face.geometry.clone(), outer, inners, face.orientation, face.tolerance));
    }

    // 相手の無い向き付き辺が切り口の輪になる
    let mut uses: BTreeMap<u64, Vec<OrientedEdge>> = BTreeMap::new();
    for face in &new_faces {
        for o in wires(face).flat_map(|w| w.edges.iter()) {
            uses.entry(o.edge.id).or_default().push(o.clone());
        }
    }
    let mut open: Vec<OrientedEdge> = Vec::new();
    for (id, list) in &uses {
        match list.len() {
            1 => open.push(OrientedEdge::new(list[0].edge.clone(), list[0].orientation.reversed())),
            2 => {}
            k => return Err(format!("edge {id} is used {k} times after the cut")),
        }
    }
    if open.len() < 3 {
        return Err(format!("the cut left {} open edges; no cap can close it", open.len()));
    }
    let mut chain = vec![open.remove(0)];
    while !open.is_empty() {
        let end = chain.last().unwrap().end_vertex().point;
        let next = open
            .iter()
            .position(|o| (o.start_vertex().point - end).norm() <= 1e-9)
            .ok_or("the cut edges do not chain into one loop")?;
        chain.push(open.remove(next));
    }
    if (chain[0].start_vertex().point - chain.last().unwrap().end_vertex().point).norm() > 1e-9 {
        return Err("the cut edges do not close into one loop".into());
    }
    if chain.iter().any(|o| s(o.start_vertex().point) != 0.0) {
        return Err("the cap loop leaves the cut plane".into());
    }
    let u = (chain[0].end_vertex().point - chain[0].start_vertex().point).normalize();
    let v = normal.cross(&u);
    let plane = PlaneSurface3::new(chain[0].start_vertex().point, u, v).ok_or("the cap plane is degenerate")?;
    new_faces.push(Face::simple(FaceGeometry::Plane(plane), Wire::new(chain)));
    let solid = Solid::try_new(Shell::closed(new_faces), solid.inner_shells.clone(), &tol).map_err(|e| e.to_string())?;
    Ok((solid, created))
}
