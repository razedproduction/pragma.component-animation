use super::*;

/// A typed parameter. Triggers clear after one update.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
pub enum Value {
    /// Scalar control.
    Float(f32),
    /// Discrete selector.
    Int(i32),
    /// Persistent switch.
    Bool(bool),
    /// Three scalar components.
    Vector([f32; 3]),
    /// One frame pulse.
    Trigger(bool),
}
impl Value {
    pub(super) fn check(self) -> Result<Self> {
        match self {
            Self::Float(x) if !x.is_finite() => Err(Invalid("scalar")),
            Self::Vector(v) if !v.iter().all(|x| x.is_finite()) => Err(Invalid("vector")),
            _ => Ok(self),
        }
    }
    pub(super) fn same(self, b: Self) -> bool {
        std::mem::discriminant(&self) == std::mem::discriminant(&b)
    }
    pub(super) fn flag(self) -> Result<bool> {
        match self {
            Self::Bool(b) | Self::Trigger(b) => Ok(b),
            _ => Err(Invalid("condition type")),
        }
    }
}
pub(super) fn number(values: &[Value], i: usize) -> Result<f32> {
    match *at(values, i)? {
        Value::Float(x) => Ok(x),
        _ => Err(Invalid("scalar pin")),
    }
}

#[derive(Debug, Deserialize)]
pub(super) enum Expr {
    Input(usize),
    Time(usize),
    Const(Value),
    Component(usize, usize),
    Add(usize, usize),
    Sub(usize, usize),
    Mul(usize, usize),
    Greater(usize, usize),
    Equal(usize, usize),
    And(usize, usize),
    Not(usize),
    Remap(usize, Vec<[f32; 2]>),
    Spring(usize, f32, f32),
}

impl Expr {
    fn args(&self) -> &[usize] {
        match self {
            Self::Input(_) | Self::Const(_) => &[],
            Self::Component(a, _) | Self::Not(a) | Self::Remap(a, _) | Self::Spring(a, ..) => {
                std::slice::from_ref(a)
            }
            _ => &[],
        }
    }
    pub(super) fn inputs(&self) -> impl Iterator<Item = usize> + '_ {
        use Expr::*;
        let pair = match *self {
            Add(a, b) | Sub(a, b) | Mul(a, b) | Greater(a, b) | Equal(a, b) | And(a, b) => {
                Some([a, b])
            }
            _ => None,
        };
        self.args()
            .iter()
            .copied()
            .chain(pair.into_iter().flatten())
    }

    pub(super) fn eval(
        &self,
        params: &[Value],
        v: &[Value],
        previous: Value,
        velocity: &mut f32,
        dt: f32,
    ) -> Result<Value> {
        use Expr::*;
        use Value::{Bool, Float};
        let f = |i| number(v, i);
        match *self {
            Input(i) => *at(params, i)?,
            Time(_) => previous,
            Const(c) => c,
            Component(i, j) => {
                let Value::Vector(x) = *at(v, i)? else {
                    return Err(Invalid("vector pin"));
                };
                Float(*at(&x, j)?)
            }
            Add(a, b) => Float(f(a)? + f(b)?),
            Sub(a, b) => Float(f(a)? - f(b)?),
            Mul(a, b) => Float(f(a)? * f(b)?),
            Greater(a, b) => Bool(f(a)? > f(b)?),
            Equal(a, b) => {
                let x = *at(v, a)?;
                let y = *at(v, b)?;
                if !x.same(y) {
                    return Err(Invalid("comparison type"));
                }
                Bool(x == y)
            }
            And(a, b) => Bool(at(v, a)?.flag()? & at(v, b)?.flag()?),
            Not(a) => Bool(!at(v, a)?.flag()?),
            Remap(i, ref points) => {
                let x = f(i)?;
                let k = points.partition_point(|[u, _]| *u < x);
                let [a, y] = *at(points, k.saturating_sub(1))?;
                let [b, z] = points.get(k).copied().unwrap_or([a, y]);
                Float(if a == b {
                    y
                } else {
                    y + (z - y) * ((x - a) / (b - a))
                })
            }
            Spring(i, omega, initial) => {
                let target = f(i)?;
                let Float(x) = previous else {
                    return Float(initial).check();
                };
                // Exact critically damped step with the target held over this tick.
                let offset = x - target;
                let c = *velocity + omega * offset;
                let decay = scalar::exp(-omega * dt);
                *velocity = (*velocity - omega * c * dt) * decay;
                if !velocity.is_finite() {
                    return Err(Invalid("spring velocity"));
                }
                Float(target + (offset + c * dt) * decay)
            }
        }
        .check()
    }
}

pub(super) fn compile(asset: &mut Asset) -> Result<Vec<Value>> {
    for v in &asset.parameters {
        v.check()?;
    }
    let mut values = Vec::new();
    let mut constant = Vec::new();
    let mut depths = Vec::new();
    for expr in &mut asset.expressions {
        if let Expr::Time(i) = expr {
            at(&asset.nodes, *i)?;
        }
        let mut fold = !matches!(expr, Expr::Input(_) | Expr::Time(_) | Expr::Spring(..));
        let mut depth = 1usize;
        for i in expr.inputs() {
            fold &= *at(&constant, i)?;
            depth = depth.max(usize::saturating_add(*at(&depths, i)?, 1));
        }
        if depth > 64 {
            return Err(Limit("expression depth"));
        }
        match expr {
            Expr::Spring(_, w, _) if *w <= 0. || !w.is_finite() => {
                return Err(Invalid("spring frequency"));
            }
            Expr::Remap(_, points) => space::axis(points.iter().map(|[x, _]| *x))?,
            _ => (),
        }
        let v = expr.eval(
            &asset.parameters,
            &values,
            if matches!(expr, Expr::Time(_)) {
                Value::Float(0.)
            } else {
                Value::Bool(false)
            },
            &mut 0.,
            0.,
        )?;
        if fold {
            *expr = Expr::Const(v)
        }
        depths.push(depth);
        constant.push(fold);
        values.push(v);
    }
    Ok(values)
}
