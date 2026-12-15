//! 3D vector/matrix math with ps2sdk `ee/math3d` conventions
//! (AFL 2.0, ps2sdk authors; scalar port of the VU-asm semantics).
//!
//! Conventions (identical to upstream `VECTOR`/`MATRIX`):
//! - Storage is row-major: element (row, col) at `m[row * 4 + col]`.
//! - Vectors are row vectors: `apply` computes `v * M` with the
//!   vector's w component replaced by 1.0 (so affine matrices in
//!   the last row carry the translation, indices 12..14).
//! - Product `a * b` applies `a` first, then `b`.
//! - `matrix_rotate` builds Z, then Y, then X rotations
//!   (right-multiplied in that order).
//!
//! Deliberate deviations from the upstream C source:
//! - `matrix_multiply` implements the (correct) EE asm semantics;
//!   upstream's non-EE fallback loop overwrites instead of
//!   accumulating and is wrong.
//! - `Vector::triangle_normal` computes the geometric normal
//!   `(b - a) x (c - a)`; upstream adds instead of subtracting,
//!   which is not a face normal.
//! - `calculate_colours` sets output w explicitly (upstream left
//!   it uninitialized before clamping).
//! - No libm: `sqrt` (Newton) and sin/cos (range reduction +
//!   Taylor) are local, matching upstream `libm` accuracy needs
//!   for sample-scale angles.

#![no_std]
#![deny(missing_docs)]

use core::ops::Index;

/// 4-component vector (`VECTOR` in math3d), 16-byte aligned.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vector(pub [f32; 4]);

/// 4x4 matrix (`MATRIX` in math3d), row-major, 16-byte aligned.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix(pub [f32; 16]);

impl Index<usize> for Vector {
    type Output = f32;
    fn index(&self, i: usize) -> &f32 {
        &self.0[i]
    }
}

impl Index<usize> for Matrix {
    type Output = f32;
    fn index(&self, i: usize) -> &f32 {
        &self.0[i]
    }
}

/// Square root (Newton iteration; no libm on this target).
pub fn sqrt(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    // Initial guess from the exponent bits.
    let bits = x.to_bits();
    let mut y = f32::from_bits((bits >> 1) + 0x1ff7_ffff);
    // A few Newton steps converge to float precision for the
    // value ranges used by sample-scale math.
    for _ in 0..6 {
        y = 0.5 * (y + x / y);
    }
    y
}

fn sin_cos(x: f32) -> (f32, f32) {
    // Range-reduce to [-pi, pi], then Taylor (matches the
    // accuracy of the ad-hoc helpers in older samples).
    const TWO_PI: f32 = 6.28318530718;
    let _ = TWO_PI;
    let mut r = x;
    let q = r / TWO_PI;
    let k = (q + if q >= 0.0 { 0.5 } else { -0.5 }) as i32 as f32;
    r -= k * TWO_PI;
    let x2 = r * r;
    let s_poly = (((1.0 / 362880.0) * x2 - 1.0 / 5040.0) * x2 + 1.0 / 120.0) * x2 - 1.0 / 6.0;
    let s = r * (1.0 + x2 * s_poly);
    let c_poly = (((-1.0 / 3628800.0) * x2 + 1.0 / 40320.0) * x2 - 1.0 / 720.0) * x2 + 1.0 / 24.0;
    let c = 1.0 + x2 * (-0.5 + x2 * c_poly);
    (s, c)
}

/// Sine of `x` (radians).
pub fn sin(x: f32) -> f32 {
    sin_cos(x).0
}

/// Cosine of `x` (radians).
pub fn cos(x: f32) -> f32 {
    sin_cos(x).1
}

impl Vector {
    /// Build from components.
    pub const fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self([x, y, z, w])
    }

    /// Zero vector.
    pub const ZERO: Self = Self([0.0; 4]);

    /// `vector_copy`.
    pub fn copy(v: &Vector) -> Self {
        *v
    }

    /// `vector_apply`: row-vector times matrix, with w replaced
    /// by 1.0 (affine convention).
    pub fn apply(&self, m: &Matrix) -> Vector {
        let v = [self.0[0], self.0[1], self.0[2], 1.0];
        let mut out = [0.0f32; 4];
        for j in 0..4 {
            let mut acc = 0.0f32;
            for i in 0..4 {
                acc += m.0[4 * i + j] * v[i];
            }
            out[j] = acc;
        }
        Vector(out)
    }

    /// `vector_clamp`: clamp every component to `[min, max]`.
    pub fn clamp(&self, min: f32, max: f32) -> Vector {
        let mut out = *self;
        for c in out.0.iter_mut() {
            if *c < min {
                *c = min;
            }
            if *c > max {
                *c = max;
            }
        }
        out
    }

    /// `vector_innerproduct`: dot of the w-normalized xyz parts
    /// (upstream quirk: both vectors' xyz are divided by their w
    /// first; identical to a plain dot for w == 1 inputs).
    pub fn inner_product(&self, other: &Vector) -> f32 {
        let a = [self.0[0] / self.0[3], self.0[1] / self.0[3], self.0[2] / self.0[3]];
        let b = [
            other.0[0] / other.0[3],
            other.0[1] / other.0[3],
            other.0[2] / other.0[3],
        ];
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }

    /// `vector_multiply`: component-wise product.
    pub fn multiply(&self, other: &Vector) -> Vector {
        Vector([
            self.0[0] * other.0[0],
            self.0[1] * other.0[1],
            self.0[2] * other.0[2],
            self.0[3] * other.0[3],
        ])
    }

    /// `vector_normalize`: unit xyz, w = 0.
    pub fn normalize(&self) -> Vector {
        let len = sqrt(self.0[0] * self.0[0] + self.0[1] * self.0[1] + self.0[2] * self.0[2]);
        if len == 0.0 {
            return Vector::ZERO;
        }
        let q = 1.0 / len;
        Vector([self.0[0] * q, self.0[1] * q, self.0[2] * q, 0.0])
    }

    /// `vector_outerproduct`: cross product xyz, w = 0.
    pub fn outer_product(&self, other: &Vector) -> Vector {
        Vector([
            self.0[1] * other.0[2] - other.0[1] * self.0[2],
            self.0[2] * other.0[0] - other.0[2] * self.0[0],
            self.0[0] * other.0[1] - other.0[0] * self.0[1],
            0.0,
        ])
    }

    /// `vector_cross_product`: cross product xyz, w = 1.
    pub fn cross_product(&self, other: &Vector) -> Vector {
        let mut out = self.outer_product(other);
        out.0[3] = 1.0;
        out
    }

    /// `vector_add`.
    pub fn add(&self, other: &Vector) -> Vector {
        Vector([
            self.0[0] + other.0[0],
            self.0[1] + other.0[1],
            self.0[2] + other.0[2],
            self.0[3] + other.0[3],
        ])
    }

    /// Unit face normal from three points (`vector_triangle_normal`,
    /// with corrected subtraction; see crate docs).
    pub fn triangle_normal(a: &Vector, b: &Vector, c: &Vector) -> Vector {
        let u = Vector::new(b.0[0] - a.0[0], b.0[1] - a.0[1], b.0[2] - a.0[2], 1.0);
        let v = Vector::new(c.0[0] - a.0[0], c.0[1] - a.0[1], c.0[2] - a.0[2], 1.0);
        u.cross_product(&v).normalize()
    }
}

impl Default for Matrix {
    fn default() -> Self {
        Self::identity()
    }
}

impl Matrix {
    /// `matrix_unit`: identity.
    pub const fn identity() -> Self {
        Self([
            1.0, 0.0, 0.0, 0.0, //
            0.0, 1.0, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ])
    }

    /// Element (row, col) at `row * 4 + col`.
    pub fn at(&self, row: usize, col: usize) -> f32 {
        self.0[row * 4 + col]
    }

    /// `matrix_copy`.
    pub fn copy(m: &Matrix) -> Self {
        *m
    }

    /// `matrix_transpose`.
    pub fn transpose(&self) -> Matrix {
        let mut out = Matrix::identity();
        for r in 0..4 {
            for c in 0..4 {
                out.0[r * 4 + c] = self.0[c * 4 + r];
            }
        }
        out
    }

    /// `matrix_multiply`: standard product in row-major storage
    /// (row-vector convention: `self` applies first).
    pub fn multiply(&self, other: &Matrix) -> Matrix {
        let mut out = Matrix([0.0; 16]);
        for r in 0..4 {
            for c in 0..4 {
                let mut acc = 0.0f32;
                for k in 0..4 {
                    acc += self.0[r * 4 + k] * other.0[k * 4 + c];
                }
                out.0[r * 4 + c] = acc;
            }
        }
        out
    }

    /// `matrix_inverse`: rigid-body inverse (transpose rotation,
    /// recompute translation), exactly as upstream.
    pub fn inverse(&self) -> Matrix {
        let mut work = self.transpose();
        work.0[0x03] = 0.0;
        work.0[0x07] = 0.0;
        work.0[0x0B] = 0.0;
        work.0[0x0C] = -(self.0[0x0C] * work.0[0x00]
            + self.0[0x0D] * work.0[0x04]
            + self.0[0x0E] * work.0[0x08]);
        work.0[0x0D] = -(self.0[0x0C] * work.0[0x01]
            + self.0[0x0D] * work.0[0x05]
            + self.0[0x0E] * work.0[0x09]);
        work.0[0x0E] = -(self.0[0x0C] * work.0[0x02]
            + self.0[0x0D] * work.0[0x06]
            + self.0[0x0E] * work.0[0x0A]);
        work.0[0x0F] = 1.0;
        work
    }

    /// `matrix_rotate`: multiply by Z, then Y, then X rotations
    /// (angles in radians, vector xyz = x/y/z angles).
    pub fn rotate(&self, rotation: &Vector) -> Matrix {
        let mut out = *self;
        // Z axis.
        let mut work = Matrix::identity();
        let (s, c) = sin_cos(rotation.0[2]);
        work.0[0x00] = c;
        work.0[0x01] = s;
        work.0[0x04] = -s;
        work.0[0x05] = c;
        out = out.multiply(&work);
        // Y axis.
        let mut work = Matrix::identity();
        let (s, c) = sin_cos(rotation.0[1]);
        work.0[0x00] = c;
        work.0[0x02] = -s;
        work.0[0x08] = s;
        work.0[0x0A] = c;
        out = out.multiply(&work);
        // X axis.
        let mut work = Matrix::identity();
        let (s, c) = sin_cos(rotation.0[0]);
        work.0[0x05] = c;
        work.0[0x06] = s;
        work.0[0x09] = -s;
        work.0[0x0A] = c;
        out.multiply(&work)
    }

    /// `matrix_scale`: multiply by a diagonal scale.
    pub fn scale(&self, scale: &Vector) -> Matrix {
        let mut work = Matrix::identity();
        work.0[0x00] = scale.0[0];
        work.0[0x05] = scale.0[1];
        work.0[0x0A] = scale.0[2];
        self.multiply(&work)
    }

    /// `matrix_translate`: multiply by a translation.
    pub fn translate(&self, translation: &Vector) -> Matrix {
        let mut work = Matrix::identity();
        work.0[0x0C] = translation.0[0];
        work.0[0x0D] = translation.0[1];
        work.0[0x0E] = translation.0[2];
        self.multiply(&work)
    }
}

/// `create_local_world`: identity rotated then translated.
pub fn create_local_world(translation: &Vector, rotation: &Vector) -> Matrix {
    Matrix::identity().rotate(rotation).translate(translation)
}

/// `create_local_light`: identity rotated.
pub fn create_local_light(rotation: &Vector) -> Matrix {
    Matrix::identity().rotate(rotation)
}

/// `create_world_view`: inverse-rotate/translate camera matrix.
pub fn create_world_view(translation: &Vector, rotation: &Vector) -> Matrix {
    let neg_t = Vector::new(
        -translation.0[0],
        -translation.0[1],
        -translation.0[2],
        translation.0[3],
    );
    let neg_r = Vector::new(-rotation.0[0], -rotation.0[1], -rotation.0[2], rotation.0[3]);
    Matrix::identity().translate(&neg_t).rotate(&neg_r)
}

/// `create_view_screen`: perspective frustum (upstream formula,
/// including the m[8]/m[9] shear terms and m[15] = 0).
pub fn create_view_screen(
    aspect: f32,
    left: f32,
    right: f32,
    bottom: f32,
    top: f32,
    near: f32,
    far: f32,
) -> Matrix {
    let left = left * aspect;
    let right = right * aspect;
    let mut m = Matrix::identity();
    m.0[0x00] = (2.0 * near) / (right - left);
    m.0[0x05] = (2.0 * near) / (top - bottom);
    m.0[0x08] = (right + left) / (right - left);
    m.0[0x09] = (top + bottom) / (top - bottom);
    m.0[0x0A] = (far + near) / (far - near);
    m.0[0x0B] = -1.0;
    m.0[0x0E] = (2.0 * far * near) / (far - near);
    m.0[0x0F] = 0.0;
    m
}

/// `create_local_screen`: local_world * world_view * view_screen.
pub fn create_local_screen(local_world: &Matrix, world_view: &Matrix, view_screen: &Matrix) -> Matrix {
    Matrix::identity()
        .multiply(local_world)
        .multiply(world_view)
        .multiply(view_screen)
}

/// `calculate_normals`: transform normals by a matrix, then
/// divide every component by w (upstream fallback semantics).
pub fn calculate_normals(output: &mut [Vector], normals: &[Vector], local_light: &Matrix) {
    for (out, n) in output.iter_mut().zip(normals.iter()) {
        let mut v = n.apply(local_light);
        let inv_w = 1.0 / v.0[3];
        for c in v.0.iter_mut() {
            *c *= inv_w;
        }
        *out = v;
    }
}

/// Light kinds for [`calculate_lights`] (`LIGHT_*` in math3d.h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LightType {
    /// `LIGHT_AMBIENT` (0): full intensity.
    Ambient = 0,
    /// `LIGHT_DIRECTIONAL` (1): `max(0, -dot(normal, direction))`.
    Directional = 1,
}

impl LightType {
    /// Map an upstream integer light type (unknown = directional
    /// with zero contribution handled by caller conventions; here
    /// unknown values panic-free map to Ambient only for 0).
    pub fn from_int(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Ambient),
            1 => Some(Self::Directional),
            _ => None,
        }
    }
}

/// `calculate_lights`: accumulate light colours per normal.
pub fn calculate_lights(
    output: &mut [Vector],
    normals: &[Vector],
    light_directions: &[Vector],
    light_colours: &[Vector],
    light_types: &[LightType],
) {
    for out in output.iter_mut() {
        *out = Vector::ZERO;
    }
    for (i, out) in output.iter_mut().enumerate() {
        if i >= normals.len() {
            break;
        }
        for l in 0..light_types.len() {
            let intensity = match light_types[l] {
                LightType::Ambient => 1.0,
                LightType::Directional => {
                    let d = -normals[i].inner_product(&light_directions[l]);
                    if d < 0.0 {
                        0.0
                    } else {
                        d
                    }
                }
            };
            if intensity > 0.0 {
                out.0[0] += light_colours[l].0[0] * intensity;
                out.0[1] += light_colours[l].0[1] * intensity;
                out.0[2] += light_colours[l].0[2] * intensity;
                out.0[3] = 1.0;
            }
        }
    }
}

/// `calculate_colours`: per-vertex colour * light, clamped to
/// [0.0, 1.99] (upstream clamp range), w forced to 1.0.
pub fn calculate_colours(output: &mut [Vector], colours: &[Vector], lights: &[Vector]) {
    for (out, (c, l)) in output.iter_mut().zip(colours.iter().zip(lights.iter())) {
        let v = Vector::new(c.0[0] * l.0[0], c.0[1] * l.0[1], c.0[2] * l.0[2], 1.0);
        *out = v.clamp(0.0, 1.99);
    }
}

/// `calculate_vertices`: transform vertices by a matrix with
/// perspective divide; clipped vertices (|x|,|y|,|z| beyond |w|)
/// collapse to (0,0,0,1), as in upstream's fallback path.
pub fn calculate_vertices(output: &mut [Vector], vertices: &[Vector], local_screen: &Matrix) {
    for (out, v) in output.iter_mut().zip(vertices.iter()) {
        let mut t = v.apply(local_screen);
        let w = t.0[3];
        let clipped = (0..3).any(|j| t.0[j] > w.abs() || t.0[j] < -w.abs());
        if clipped {
            t.0[0] = 0.0;
            t.0[1] = 0.0;
            t.0[2] = 0.0;
            t.0[3] = 1.0;
        } else {
            let inv_w = 1.0 / w;
            t.0[0] *= inv_w;
            t.0[1] *= inv_w;
            t.0[2] *= inv_w;
        }
        *out = t;
    }
}
