use super::*;

pub(super) type Triangle = [(f32, f32, usize); 3];

pub(super) fn axis(xs: impl Iterator<Item = f32>) -> Result<()> {
    let mut prev = f32::NEG_INFINITY;
    let mut count = 0usize;
    for x in xs {
        if !x.is_finite() || x <= prev {
            return Err(Invalid("blend axis"));
        }
        prev = x;
        count = count.saturating_add(1);
    }
    if count < 2 {
        return Err(Invalid("axis length"));
    }
    Ok(())
}

pub(super) fn linear(x: f32, points: &[(f32, usize)]) -> Result<(usize, usize, f32)> {
    let k = points.partition_point(|(u, _)| *u < x);
    let &(a, i) = at(points, k.saturating_sub(1))?;
    let &(b, j) = points.get(k).unwrap_or(&(a, i));
    let t = if a == b {
        0.
    } else {
        (f64::from(x) - f64::from(a)) / (f64::from(b) - f64::from(a))
    };
    Ok((i, j, t as f32))
}

type Point = (f64, f64);
fn sub(a: Point, b: Point) -> Point {
    (a.0 - b.0, a.1 - b.1)
}
fn cross(a: Point, b: Point) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
fn dot(a: Point, b: Point) -> f64 {
    a.0 * b.0 + a.1 * b.1
}
fn coords(t: &Triangle) -> [Point; 3] {
    t.map(|(x, y, _)| (f64::from(x), f64::from(y)))
}

pub(super) fn validate(t: &Triangle) -> Result<()> {
    let [a, b, c] = coords(t);
    let area = cross(sub(b, a), sub(c, a));
    if !area.is_finite() || area == 0. {
        return Err(Invalid("triangle"));
    }
    Ok(())
}

/// Use the first containing triangle. Outside the mesh project onto the nearest edge.
pub(super) fn planar(x: f32, y: f32, mesh: &[Triangle]) -> Result<[(usize, f32); 3]> {
    let p = (f64::from(x), f64::from(y));
    let mut best = f64::INFINITY;
    let mut weights = None;
    for t in mesh {
        let [a, b, c] = coords(t);
        let [i, j, k] = t.map(|(_, _, i)| i);
        let area = cross(sub(b, a), sub(c, a));
        let v = cross(sub(p, a), sub(c, a)) / area;
        let w = cross(sub(b, a), sub(p, a)) / area;
        let u = 1. - v - w;
        if u >= 0. && v >= 0. && w >= 0. {
            return Ok([(i, u as f32), (j, v as f32), (k, w as f32)]);
        }
        for (start, end, l, r) in [(a, b, i, j), (b, c, j, k), (c, a, k, i)] {
            let d = sub(end, start);
            let q = sub(p, start);
            let f = (dot(q, d) / dot(d, d)).clamp(0., 1.);
            let diff = sub(q, (d.0 * f, d.1 * f));
            let dist = dot(diff, diff);
            if dist < best {
                best = dist;
                weights = Some([(l, (1. - f) as f32), (r, f as f32), (l, 0.)]);
            }
        }
    }
    weights.ok_or(Layout)
}
