use godot::prelude::*;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

struct QemExtension;

#[gdextension]
unsafe impl ExtensionLibrary for QemExtension {}

const MIN_TRIANGLES: usize = 4;
const WELD_SCALE: f64 = 100_000.0;
const MIN_NORMAL_COS: f64 = 0.2;
const EPS: f64 = 1e-12;

type Quad = [f64; 10];

#[derive(Clone, Copy, Debug)]
struct V3 {
    x: f64,
    y: f64,
    z: f64,
}

impl V3 {
    fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
    fn add(self, o: V3) -> V3 {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
    fn sub(self, o: V3) -> V3 {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
    fn scale(self, s: f64) -> V3 {
        V3::new(self.x * s, self.y * s, self.z * s)
    }
    fn dot(self, o: V3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    fn cross(self, o: V3) -> V3 {
        V3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    fn length_sq(self) -> f64 {
        self.dot(self)
    }
}

// ------------------------------------------------------------
// QUADRICS AND ERROR
// ------------------------------------------------------------

fn add_plane(q: &mut Quad, n: V3, d: f64, w: f64) {
    let (x, y, z) = (n.x, n.y, n.z);
    q[0] += w * x * x;
    q[1] += w * x * y;
    q[2] += w * x * z;
    q[3] += w * x * d;
    q[4] += w * y * y;
    q[5] += w * y * z;
    q[6] += w * y * d;
    q[7] += w * z * z;
    q[8] += w * z * d;
    q[9] += w * d * d;
}

fn quad_error(q: &Quad, v: V3) -> f64 {
    let (x, y, z) = (v.x, v.y, v.z);
    q[0] * x * x
        + 2.0 * q[1] * x * y
        + 2.0 * q[2] * x * z
        + 2.0 * q[3] * x
        + q[4] * y * y
        + 2.0 * q[5] * y * z
        + 2.0 * q[6] * y
        + q[7] * z * z
        + 2.0 * q[8] * z
        + q[9]
}

fn optimal_point(q: &Quad) -> Option<V3> {
    let (a00, a01, a02) = (q[0], q[1], q[2]);
    let (a11, a12) = (q[4], q[5]);
    let a22 = q[7];
    let det = a00 * (a11 * a22 - a12 * a12)
        - a01 * (a01 * a22 - a12 * a02)
        + a02 * (a01 * a12 - a11 * a02);
    if det.abs() < EPS {
        return None;
    }
    let r = V3::new(q[3], q[6], q[8]);
    let c00 = a11 * a22 - a12 * a12;
    let c01 = a02 * a12 - a01 * a22;
    let c02 = a01 * a12 - a11 * a02;
    let c11 = a00 * a22 - a02 * a02;
    let c12 = a01 * a02 - a00 * a12;
    let c22 = a00 * a11 - a01 * a01;
    let inv = 1.0 / det;
    Some(V3::new(
        -(c00 * r.x + c01 * r.y + c02 * r.z) * inv,
        -(c01 * r.x + c11 * r.y + c12 * r.z) * inv,
        -(c02 * r.x + c12 * r.y + c22 * r.z) * inv,
    ))
}

fn best_position(q: &Quad, pa: V3, pb: V3) -> (f64, V3) {
    let mut best_p = pa;
    let mut best_c = quad_error(q, pa);
    let c = quad_error(q, pb);
    if c < best_c {
        best_c = c;
        best_p = pb;
    }
    let mid = pa.add(pb).scale(0.5);
    let c = quad_error(q, mid);
    if c < best_c {
        best_c = c;
        best_p = mid;
    }
    if let Some(opt) = optimal_point(q) {
        let c = quad_error(q, opt);
        if c < best_c {
            best_c = c;
            best_p = opt;
        }
    }
    (best_c, best_p)
}

// ------------------------------------------------------------
// HEAP ENTRY (BinaryHeap pops the lowest cost first)
// ------------------------------------------------------------

#[derive(Clone, Copy)]
struct Edge {
    cost: f64,
    keep: usize,
    other: usize,
    stamp_keep: u32,
    stamp_other: u32,
    pos: V3,
}

impl PartialEq for Edge {
    fn eq(&self, o: &Self) -> bool {
        self.cost == o.cost
    }
}
impl Eq for Edge {}
impl PartialOrd for Edge {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Edge {
    fn cmp(&self, o: &Self) -> Ordering {
        o.cost.partial_cmp(&self.cost).unwrap_or(Ordering::Equal)
    }
}

fn push_edge(
    heap: &mut BinaryHeap<Edge>,
    quad: &[Quad],
    pos: &[V3],
    vstamp: &[u32],
    keep: usize,
    other: usize,
) {
    let mut q = [0.0; 10];
    for k in 0..10 {
        q[k] = quad[keep][k] + quad[other][k];
    }
    let (cost, p) = best_position(&q, pos[keep], pos[other]);
    heap.push(Edge {
        cost,
        keep,
        other,
        stamp_keep: vstamp[keep],
        stamp_other: vstamp[other],
        pos: p,
    });
}

// ------------------------------------------------------------
// COLLAPSE VALIDITY
// ------------------------------------------------------------

fn flip_safe(
    pos: &[V3],
    tv: &[usize],
    alive: &[bool],
    vert_tris: &[Vec<usize>],
    a: usize,
    b: usize,
    v: V3,
) -> bool {
    for &owner in &[a, b] {
        for &t in &vert_tris[owner] {
            if !alive[t] {
                continue;
            }
            let k = t * 3;
            let (i0, i1, i2) = (tv[k], tv[k + 1], tv[k + 2]);
            let has_a = i0 == a || i1 == a || i2 == a;
            let has_b = i0 == b || i1 == b || i2 == b;
            if has_a && has_b {
                continue;
            }
            let old_n = pos[i1].sub(pos[i0]).cross(pos[i2].sub(pos[i0]));
            let at = |i: usize| if i == a || i == b { v } else { pos[i] };
            let new_n = at(i1).sub(at(i0)).cross(at(i2).sub(at(i0)));
            let ol = old_n.length_sq();
            let nl = new_n.length_sq();
            if ol < EPS || nl < EPS {
                continue;
            }
            if old_n.dot(new_n) / (ol * nl).sqrt() < MIN_NORMAL_COS {
                return false;
            }
        }
    }
    true
}

// ------------------------------------------------------------
// OUTPUT HELPERS
// ------------------------------------------------------------

fn compact(pos: &[V3], tv: &[usize], alive: &[bool]) -> (Vec<V3>, Vec<usize>) {
    let mut remap = vec![usize::MAX; pos.len()];
    let mut out_v = Vec::new();
    let mut out_i = Vec::new();
    for t in 0..alive.len() {
        if !alive[t] {
            continue;
        }
        for j in 0..3 {
            let old = tv[t * 3 + j];
            if remap[old] == usize::MAX {
                remap[old] = out_v.len();
                out_v.push(pos[old]);
            }
            out_i.push(remap[old]);
        }
    }
    (out_v, out_i)
}

// ------------------------------------------------------------
// DECIMATION
// ------------------------------------------------------------

fn simplify_core(vertices: &[V3], indices: &[usize], ratio: f64) -> (Vec<V3>, Vec<usize>) {
    let ratio = ratio.clamp(0.01, 1.0);
    if vertices.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let idx: Vec<usize> = if indices.is_empty() {
        (0..vertices.len()).collect()
    } else {
        indices.to_vec()
    };

    // 1. Weld duplicate positions.
    let mut pos: Vec<V3> = Vec::new();
    let mut lookup: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let mut remap = vec![0usize; vertices.len()];
    for (i, p) in vertices.iter().enumerate() {
        let key = (
            (p.x * WELD_SCALE).round() as i64,
            (p.y * WELD_SCALE).round() as i64,
            (p.z * WELD_SCALE).round() as i64,
        );
        let id = match lookup.get(&key) {
            Some(&id) => id,
            None => {
                let id = pos.len();
                pos.push(*p);
                lookup.insert(key, id);
                id
            }
        };
        remap[i] = id;
    }

    // 2. Build triangles, dropping degenerate ones.
    let mut tv: Vec<usize> = Vec::new();
    for t in idx.chunks_exact(3) {
        let a = remap[t[0]];
        let b = remap[t[1]];
        let c = remap[t[2]];
        if a == b || b == c || c == a {
            continue;
        }
        tv.extend_from_slice(&[a, b, c]);
    }

    let tcount = tv.len() / 3;
    if tcount == 0 {
        return (Vec::new(), Vec::new());
    }

    let target = MIN_TRIANGLES.max(((tcount as f64) * ratio).ceil() as usize);
    let mut alive = vec![true; tcount];
    if tcount <= target {
        return compact(&pos, &tv, &alive);
    }

    // 3. Area-weighted quadrics per vertex.
    let vcount = pos.len();
    let mut quad: Vec<Quad> = vec![[0.0; 10]; vcount];
    for t in 0..tcount {
        let k = t * 3;
        let p0 = pos[tv[k]];
        let p1 = pos[tv[k + 1]];
        let p2 = pos[tv[k + 2]];
        let cr = p1.sub(p0).cross(p2.sub(p0));
        let area2 = cr.length_sq().sqrt();
        if area2 < EPS {
            continue;
        }
        let n = cr.scale(1.0 / area2);
        let d = -n.dot(p0);
        for j in 0..3 {
            add_plane(&mut quad[tv[k + j]], n, d, area2);
        }
    }

    // 4. Vertex to incident triangles.
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); vcount];
    for t in 0..tcount {
        for j in 0..3 {
            vert_tris[tv[t * 3 + j]].push(t);
        }
    }
    let mut valive = vec![true; vcount];
    let mut vstamp = vec![0u32; vcount];

    // 5. Seed the heap with every unique edge once.
    let mut heap: BinaryHeap<Edge> = BinaryHeap::new();
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    for t in 0..tcount {
        for j in 0..3 {
            let a = tv[t * 3 + j];
            let b = tv[t * 3 + (j + 1) % 3];
            if seen.insert((a.min(b), a.max(b))) {
                push_edge(&mut heap, &quad, &pos, &vstamp, a, b);
            }
        }
    }

    // 6. Greedy collapse until the target is reached.
    let mut remaining = tcount;
    while remaining > target {
        let Some(e) = heap.pop() else { break };
        let (a, b) = (e.keep, e.other);
        if !valive[a] || !valive[b] {
            continue;
        }
        if vstamp[a] != e.stamp_keep || vstamp[b] != e.stamp_other {
            continue; // stale entry
        }
        if !flip_safe(&pos, &tv, &alive, &vert_tris, a, b, e.pos) {
            continue;
        }

        // Commit: b merges into a at position e.pos.
        pos[a] = e.pos;
        let qb = quad[b];
        for k in 0..10 {
            quad[a][k] += qb[k];
        }
        valive[b] = false;
        vstamp[a] += 1;

        let bl = std::mem::take(&mut vert_tris[b]);
        let mut al = std::mem::take(&mut vert_tris[a]);
        for &t in &bl {
            if !alive[t] {
                continue;
            }
            let k = t * 3;
            for j in 0..3 {
                if tv[k + j] == b {
                    tv[k + j] = a;
                }
            }
            if tv[k] == tv[k + 1] || tv[k + 1] == tv[k + 2] || tv[k + 2] == tv[k] {
                alive[t] = false;
                remaining -= 1;
            } else {
                al.push(t);
            }
        }
        let kept: Vec<usize> = al.into_iter().filter(|&t| alive[t]).collect();
        vert_tris[a] = kept;

        // Re-push only the edges that touch a.
        let mut seen_n: HashSet<usize> = HashSet::new();
        for i in 0..vert_tris[a].len() {
            let t = vert_tris[a][i];
            for j in 0..3 {
                let nb = tv[t * 3 + j];
                if nb == a || !seen_n.insert(nb) {
                    continue;
                }
                push_edge(&mut heap, &quad, &pos, &vstamp, a, nb);
            }
        }
    }

    compact(&pos, &tv, &alive)
}

// ------------------------------------------------------------
// NORMALS
// ------------------------------------------------------------

fn calculate_normals(vertices: &[V3], indices: &[usize]) -> Vec<V3> {
    let mut normals = vec![V3::new(0.0, 0.0, 0.0); vertices.len()];
    for t in indices.chunks_exact(3) {
        let (a, b, c) = (t[0], t[1], t[2]);
        let n = vertices[b].sub(vertices[a]).cross(vertices[c].sub(vertices[a]));
        normals[a] = normals[a].add(n);
        normals[b] = normals[b].add(n);
        normals[c] = normals[c].add(n);
    }
    for n in normals.iter_mut() {
        let l2 = n.length_sq();
        *n = if l2 > EPS {
            n.scale(1.0 / l2.sqrt())
        } else {
            V3::new(0.0, 1.0, 0.0)
        };
    }
    normals
}

// ------------------------------------------------------------
// GODOT INTERFACE
// ------------------------------------------------------------

fn from_packed(v: &PackedVector3Array) -> Vec<V3> {
    v.as_slice()
        .iter()
        .map(|p| V3::new(p.x as f64, p.y as f64, p.z as f64))
        .collect()
}

fn to_packed_v(v: &[V3]) -> PackedVector3Array {
    let out: Vec<Vector3> = v
        .iter()
        .map(|p| Vector3::new(p.x as f32, p.y as f32, p.z as f32))
        .collect();
    PackedVector3Array::from(out.as_slice())
}

#[derive(GodotClass)]
#[class(init, base=RefCounted)]
struct RustQEMSimplifier {
    base: Base<RefCounted>,
}

#[godot_api]
impl RustQEMSimplifier {
    /// Returns {"vertices": PackedVector3Array, "indices": PackedInt32Array}
    #[func]
    fn simplify_data(
        &self,
        vertices: PackedVector3Array,
        indices: PackedInt32Array,
        ratio: f64,
    ) -> VarDictionary {
        let v = from_packed(&vertices);
        let i: Vec<usize> = indices.as_slice().iter().map(|&x| x as usize).collect();
        let (out_v, out_i) = simplify_core(&v, &i, ratio);

        let out_idx: Vec<i32> = out_i.iter().map(|&x| x as i32).collect();
        let mut dict = VarDictionary::new();
        dict.set("vertices", to_packed_v(&out_v));
        dict.set("indices", PackedInt32Array::from(out_idx.as_slice()));
        dict
    }

    /// Returns one normal per vertex.
    #[func]
    fn calculate_normals(
        &self,
        vertices: PackedVector3Array,
        indices: PackedInt32Array,
    ) -> PackedVector3Array {
        let v = from_packed(&vertices);
        let i: Vec<usize> = indices.as_slice().iter().map(|&x| x as usize).collect();
        to_packed_v(&calculate_normals(&v, &i))
    }
}
