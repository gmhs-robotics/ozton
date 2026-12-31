//! Robust least squares with column scaling and a rank check. A constant
//! speed run cannot separate static friction, viscous loss and inertia.
use nalgebra::{DMatrix, DVector};

pub(super) type Sample<const N: usize> = ([f64; N], f64);

pub(super) struct Fit<const N: usize> {
    pub coefficients: [f64; N],
    pub rms: f64,
    pub n: usize,
}

pub(super) fn median(mut values: Vec<f64>) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_unstable_by(f64::total_cmp);
    let mid = values.len() / 2;
    Some(values[mid].midpoint(values[(values.len() - 1) / 2]))
}

pub(super) fn error<const N: usize>(rows: &[Sample<N>], coefficients: &[f64; N]) -> f64 {
    (rows
        .iter()
        .map(|(x, y)| (dot(x, coefficients) - y).powi(2))
        .sum::<f64>()
        / rows.len() as f64)
        .sqrt()
}

fn dot<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(super) fn solve<const N: usize>(rows: &[Sample<N>]) -> Option<Fit<N>> {
    let n = rows.len();
    // Require residual degrees of freedom and at least four observations per coefficient.
    if n < 4 * N
        || rows
            .iter()
            .any(|(x, y)| !y.is_finite() || !x.iter().all(|v| v.is_finite()))
    {
        return None;
    }
    let mut weights = vec![1.; n];
    let mut coefficients = [0.; N];
    for _ in 0..8 {
        let matrix = DMatrix::from_fn(n, N, |i, j| rows[i].0[j] * weights[i]);
        let y = DVector::from_fn(n, |i, _| rows[i].1 * weights[i]);
        let solution = solve_scaled(matrix, &y)?;
        coefficients = std::array::from_fn(|i| solution[i]);
        let residuals: Vec<_> = rows
            .iter()
            .map(|(x, y)| (dot(x, &coefficients) - y).abs())
            .collect();
        // Huber cutoff at 95% Gaussian efficiency, scale from median absolute residual.
        let cutoff = 1.345 * median(residuals.clone())? / 0.67449;
        if cutoff < 1e-12 {
            break;
        }
        for (weight, r) in weights.iter_mut().zip(residuals) {
            *weight = (cutoff / r.max(cutoff)).sqrt();
        }
    }
    Some(Fit {
        coefficients,
        rms: error(rows, &coefficients),
        n,
    })
}

pub(super) fn solve_scaled(
    mut matrix: DMatrix<f64>,
    target: &DVector<f64>,
) -> Option<DVector<f64>> {
    if matrix.ncols() == 0 || matrix.nrows() < 4 * matrix.ncols() || matrix.nrows() != target.len()
    {
        return None;
    }
    let mut scales = Vec::with_capacity(matrix.ncols());
    for mut column in matrix.column_iter_mut() {
        let scale = column.norm();
        if scale <= f64::EPSILON || !scale.is_finite() {
            return None;
        }
        scales.push(scale);
        column.unscale_mut(scale);
    }
    let svd = matrix.svd(true, true);
    // Reject even numerically full-rank fits when noise is amplified >100x.
    if svd.singular_values.min() < svd.singular_values.max() / 100. {
        return None;
    }
    let mut solution = svd.solve(target, f64::EPSILON).ok()?;
    for (value, scale) in solution.iter_mut().zip(scales) {
        *value /= scale;
    }
    solution.iter().all(|x| x.is_finite()).then_some(solution)
}
