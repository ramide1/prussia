//! `libvux` port: VU0/VU1 matrix/vector helpers (software
//! `Vux*` surface transliterated from `vusw.c`, global state
//! and setters from `vux.c`), plus the `Vu0*` hardware-named
//! entry points computed in software with identical math.
//!
//! Deviations from upstream:
//! - `Vu0*` (vuhw.c) run on the VU0 via COP2 asm upstream;
//!   here they delegate to the software implementations
//!   (same results, no VU0 occupancy). No in-tree consumer
//!   distinguishes the two paths.
//! - `VuxVectorNormal0` upstream divides the *output* vector
//!   (uninitialized unless aliased) by the input length; here
//!   it correctly normalizes the input into the output.
//! - `sin`/`cos`/`sqrt` come from `prussia_math3d`
//!   (polynomial approximations, ~1e-5 class) instead of
//!   libm's `cosf`/`sinf`/`sqrtf`.
//! - Globals are statics initialized to the post-`VuInit()`
//!   state (upstream's constructor runs `VuInit` at load);
//!   call [`vu_init`] to reset explicitly.
//!
//! AFL 2.0 attribution: transliterated from ps2sdk
//! `ee/libvux` (Lion, 2009).

use prussia_math3d::{cos, sin, sqrt};

/// `VU_MATRIX` (`libvux.h`): 4x4 float matrix, row-major as
/// stored (`m[row][col]`), 16-byte aligned.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug)]
pub struct VuMatrix {
    /// Matrix elements `[row][col]`.
    pub m: [[f32; 4]; 4],
}

/// `VU_VECTOR`: 4-float vector, 16-byte aligned.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuVector {
    /// X component.
    pub x: f32,
    /// Y component.
    pub y: f32,
    /// Z component.
    pub z: f32,
    /// W component.
    pub w: f32,
}

/// `VU_SXYZ`: screen coordinates in GS 12.4 format + 32-bit z.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuSxyz {
    /// X (0:12:4).
    pub x: u16,
    /// Y (0:12:4).
    pub y: u16,
    /// Z.
    pub z: u32,
}

/// `VU_SXYZF`: screen coordinates with fog coefficient byte
/// packed into the top byte of `z` (upstream bitfield layout:
/// `z:24` then `f:u8` in one 32-bit word).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuSxyzf {
    /// X (0:12:4).
    pub x: u16,
    /// Y (0:12:4).
    pub y: u16,
    /// Z (low 24 bits) and fog (top byte): `z | f << 24`.
    pub zf: u32,
}

impl VuSxyzf {
    /// Z depth (low 24 bits).
    pub fn z(&self) -> u32 {
        self.zf & 0x00ff_ffff
    }
    /// Fog coefficient (top byte).
    pub fn f(&self) -> u8 {
        (self.zf >> 24) as u8
    }
    /// Build from parts.
    pub fn new(x: u16, y: u16, z: u32, f: u8) -> Self {
        Self {
            x,
            y,
            zf: (z & 0x00ff_ffff) | ((f as u32) << 24),
        }
    }
}

/// `VU_CVECTOR`: byte color + float q.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuCvector {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// Alpha.
    pub a: u8,
    /// Q.
    pub q: f32,
}

/// `VU_FCVECTOR`: float color vector.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuFcvector {
    /// Red.
    pub r: f32,
    /// Green.
    pub g: f32,
    /// Blue.
    pub b: f32,
    /// Alpha.
    pub a: f32,
}

/// `VU_FLAT_LIGHT`: flat-shading light (direction + color).
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct VuFlatLight {
    /// Light direction.
    pub direction: VuVector,
    /// Light color.
    pub color: VuFcvector,
}

/// `VU_LIGHT_TYPE_FLAT` (`libvux.h`).
pub const VU_LIGHT_TYPE_FLAT: u32 = 0x10;

/// `ftoi4`: float to GS 12.4 fixed point.
pub fn ftoi4(f: f32) -> u16 {
    ((f * 16.0) as i32) as u16
}

const IDENTITY: VuMatrix = VuMatrix {
    m: [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
};

/// Upstream global `VuWorldMatrix` (`vux.c`).
pub static mut VU_WORLD_MATRIX: VuMatrix = IDENTITY;
/// Upstream global `VuViewMatrix`.
pub static mut VU_VIEW_MATRIX: VuMatrix = IDENTITY;
/// Upstream global `VuPrjectionMatrix` (upstream spelling).
pub static mut VU_PRJECTION_MATRIX: VuMatrix = IDENTITY;
/// Upstream global `VuLocalScreenMatrix`.
pub static mut VU_LOCAL_SCREEN_MATRIX: VuMatrix = IDENTITY;
/// Upstream global `vu_projection` (perspective scale, type 0).
pub static mut VU_PROJECTION: f32 = 500.0;
/// Upstream global `vu_projection_type` (0 = `vu_projection`, 1 = matrix).
pub static mut VU_PROJECTION_TYPE: i32 = 0;
/// Upstream global `vu_offset_x`.
pub static mut VU_OFFSET_X: u16 = 2048;
/// Upstream global `vu_offset_y`.
pub static mut VU_OFFSET_Y: u16 = 2048;
/// Upstream global `vu_light_ambient`.
pub static mut VU_LIGHT_AMBIENT: VuFcvector = VuFcvector {
    r: 0.2,
    g: 0.2,
    b: 0.2,
    a: 1.0,
};
/// Upstream global `vu_fog_near`.
pub static mut VU_FOG_NEAR: f32 = 25000.0;
/// Upstream global `vu_fog_far`.
pub static mut VU_FOG_FAR: f32 = 45000.0;
/// Upstream global `vu_near_plane_w`.
pub static mut VU_NEAR_PLANE_W: f32 = 300.0;
/// Upstream global `vu_near_plane_h`.
pub static mut VU_NEAR_PLANE_H: f32 = 300.0;

/// `VuInit` (`vux.c`): reset all globals to upstream defaults.
pub fn vu_init() {
    unsafe {
        VU_WORLD_MATRIX = IDENTITY;
        VU_VIEW_MATRIX = IDENTITY;
        VU_PRJECTION_MATRIX = IDENTITY;
        VU_LOCAL_SCREEN_MATRIX = IDENTITY;
        VU_OFFSET_X = 2048;
        VU_OFFSET_Y = 2048;
        VU_PROJECTION = 500.0;
        VU_PROJECTION_TYPE = 0;
        VU_LIGHT_AMBIENT = VuFcvector {
            r: 0.2,
            g: 0.2,
            b: 0.2,
            a: 1.0,
        };
        VU_FOG_NEAR = 25000.0;
        VU_FOG_FAR = 45000.0;
        VU_NEAR_PLANE_W = 300.0;
        VU_NEAR_PLANE_H = 300.0;
    }
}

/// `VuSetGeometryXYOffset`.
pub fn vu_set_geometry_xy_offset(x: u16, y: u16) {
    unsafe {
        VU_OFFSET_X = x;
        VU_OFFSET_Y = y;
    }
}

/// `VuSetProjection`: perspective scale (projection type 0).
pub fn vu_set_projection(z: f32) {
    unsafe {
        VU_PROJECTION = z;
        VU_PROJECTION_TYPE = 0;
    }
}

/// `VuSetProjectionMatrix`: upload the projection matrix
/// (`None` resets to identity); selects projection type 1.
pub fn vu_set_projection_matrix(projection: Option<&VuMatrix>) {
    unsafe {
        VU_PRJECTION_MATRIX = projection.copied().unwrap_or(IDENTITY);
        VU_PROJECTION_TYPE = 1;
    }
}

/// `VuSetProjectionType`.
pub fn vu_set_projection_type(typ: u32) {
    unsafe {
        VU_PROJECTION_TYPE = typ as i32;
    }
}

/// `VuSetWorldMatrix` (`None` resets to identity).
pub fn vu_set_world_matrix(world: Option<&VuMatrix>) {
    unsafe {
        VU_WORLD_MATRIX = world.copied().unwrap_or(IDENTITY);
    }
}

/// `VuSetViewMatrix` (`None` resets to identity).
pub fn vu_set_view_matrix(view: Option<&VuMatrix>) {
    unsafe {
        VU_VIEW_MATRIX = view.copied().unwrap_or(IDENTITY);
    }
}

/// `VuSetLocalScreenMatrix` (`None` resets to identity).
pub fn vu_set_local_screen_matrix(m: Option<&VuMatrix>) {
    unsafe {
        VU_LOCAL_SCREEN_MATRIX = m.copied().unwrap_or(IDENTITY);
    }
}

/// `VuSetProjectionNearPlaneWH`.
pub fn vu_set_projection_near_plane_wh(w: u32, h: u32) {
    unsafe {
        VU_NEAR_PLANE_W = w as f32;
        VU_NEAR_PLANE_H = h as f32;
    }
}

/// `VuSetAmbientLight`.
pub fn vu_set_ambient_light(r: f32, g: f32, b: f32) {
    unsafe {
        VU_LIGHT_AMBIENT.r = r;
        VU_LIGHT_AMBIENT.g = g;
        VU_LIGHT_AMBIENT.b = b;
        VU_LIGHT_AMBIENT.a = 1.0;
    }
}

// ---------- software matrix/vector ops (vusw.c) ----------

/// `VuxResetMatrix`: identity.
pub fn vux_reset_matrix(m: &mut VuMatrix) {
    *m = IDENTITY;
}

/// `VuxIdMatrix`: identity (upstream alias of reset).
pub fn vux_id_matrix(m: &mut VuMatrix) {
    vux_reset_matrix(m);
}

/// `VuxRotMatrixX`.
pub fn vux_rot_matrix_x(m: &mut VuMatrix, x: f32) {
    let (sn, cs) = (sin(x), cos(x));
    m.m[1][1] = cs;
    m.m[1][2] = sn;
    m.m[2][1] = -sn;
    m.m[2][2] = cs;
}

/// `VuxRotMatrixY`.
pub fn vux_rot_matrix_y(m: &mut VuMatrix, y: f32) {
    let (sn, cs) = (sin(y), cos(y));
    m.m[0][0] = cs;
    m.m[0][2] = -sn;
    m.m[2][0] = sn;
    m.m[2][2] = cs;
}

/// `VuxRotMatrixZ`.
pub fn vux_rot_matrix_z(m: &mut VuMatrix, z: f32) {
    let (sn, cs) = (sin(z), cos(z));
    m.m[0][0] = cs;
    m.m[0][1] = sn;
    m.m[1][0] = -sn;
    m.m[1][1] = cs;
}

/// `VuxMulMatrix`: `out = m1 * m0` in upstream's flat-index
/// formulation (pA=m1 rows, pB=m0), reproduced exactly.
pub fn vux_mul_matrix(m0: &VuMatrix, m1: &VuMatrix, out: &mut VuMatrix) {
    let a = flat(m1);
    let b = flat(m0);
    let mut pm = [0f32; 16];
    for i in 0..4 {
        for j in 0..4 {
            for k in 0..4 {
                pm[4 * i + j] += a[4 * k + j] * b[4 * i + k];
            }
        }
    }
    unflat(&mut out.m, &pm);
}

fn flat(m: &VuMatrix) -> [f32; 16] {
    let mut f = [0f32; 16];
    for i in 0..4 {
        for j in 0..4 {
            f[4 * i + j] = m.m[i][j];
        }
    }
    f
}

fn unflat(m: &mut [[f32; 4]; 4], f: &[f32; 16]) {
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = f[4 * i + j];
        }
    }
}

/// `VuxRotMatrix`: reset then `Y * (Z * X)` via mul chain.
pub fn vux_rot_matrix(m: &mut VuMatrix, r: &VuVector) {
    vux_reset_matrix(m);
    let mut mx = *m;
    let mut my = *m;
    let mut mz = *m;
    vux_rot_matrix_x(&mut mx, r.x);
    vux_rot_matrix_y(&mut my, r.y);
    vux_rot_matrix_z(&mut mz, r.z);
    let mut m0 = *m;
    vux_mul_matrix(&mz, &mx, &mut m0);
    vux_mul_matrix(&my, &m0, m);
}

/// `VuxRotMatrixXYZ`.
pub fn vux_rot_matrix_xyz(m: &mut VuMatrix, x: f32, y: f32, z: f32) {
    vux_reset_matrix(m);
    let mut mx = *m;
    let mut my = *m;
    let mut mz = *m;
    vux_rot_matrix_x(&mut mx, x);
    vux_rot_matrix_y(&mut my, y);
    vux_rot_matrix_z(&mut mz, z);
    let mut m0 = *m;
    vux_mul_matrix(&mz, &mx, &mut m0);
    vux_mul_matrix(&my, &m0, m);
}

/// `VuxTransMatrix`.
pub fn vux_trans_matrix(m: &mut VuMatrix, t: &VuVector) {
    m.m[3] = [t.x, t.y, t.z, 1.0];
}

/// `VuxTransMatrixXYZ`.
pub fn vux_trans_matrix_xyz(m: &mut VuMatrix, x: f32, y: f32, z: f32) {
    m.m[3] = [x, y, z, 1.0];
}

/// `VuxScaleMatrix`.
pub fn vux_scale_matrix(m: &mut VuMatrix, s: &VuVector) {
    let mut w = IDENTITY;
    w.m[0][0] = s.x;
    w.m[1][1] = s.y;
    w.m[2][2] = s.z;
    let base = *m;
    vux_mul_matrix(&base, &w, m);
}

/// `VuxScaleMatrixXYZ`.
pub fn vux_scale_matrix_xyz(m: &mut VuMatrix, x: f32, y: f32, z: f32) {
    let mut w = IDENTITY;
    w.m[0][0] = x;
    w.m[1][1] = y;
    w.m[2][2] = z;
    let base = *m;
    vux_mul_matrix(&base, &w, m);
}

/// `VuxInverseMatrix`: adjugate/determinant inversion,
/// transliterated index-for-index.
pub fn vux_inverse_matrix(in_m: &VuMatrix, mat: &mut VuMatrix) {
    let m = flat(in_m);
    let mut src = [0f32; 16];
    for i in 0..4 {
        src[i] = m[i * 4];
        src[i + 4] = m[i * 4 + 1];
        src[i + 8] = m[i * 4 + 2];
        src[i + 12] = m[i * 4 + 3];
    }
    let mut tmp = [0f32; 12];
    tmp[0] = src[10] * src[15];
    tmp[1] = src[11] * src[14];
    tmp[2] = src[9] * src[15];
    tmp[3] = src[11] * src[13];
    tmp[4] = src[9] * src[14];
    tmp[5] = src[10] * src[13];
    tmp[6] = src[8] * src[15];
    tmp[7] = src[11] * src[12];
    tmp[8] = src[8] * src[14];
    tmp[9] = src[10] * src[12];
    tmp[10] = src[8] * src[13];
    tmp[11] = src[9] * src[12];
    let mut out = [0f32; 16];
    out[0] = tmp[0] * src[5] + tmp[3] * src[6] + tmp[4] * src[7];
    out[0] -= tmp[1] * src[5] + tmp[2] * src[6] + tmp[5] * src[7];
    out[1] = tmp[1] * src[4] + tmp[6] * src[6] + tmp[9] * src[7];
    out[1] -= tmp[0] * src[4] + tmp[7] * src[6] + tmp[8] * src[7];
    out[2] = tmp[2] * src[4] + tmp[7] * src[5] + tmp[10] * src[7];
    out[2] -= tmp[3] * src[4] + tmp[6] * src[5] + tmp[11] * src[7];
    out[3] = tmp[5] * src[4] + tmp[8] * src[5] + tmp[11] * src[6];
    out[3] -= tmp[4] * src[4] + tmp[9] * src[5] + tmp[10] * src[6];
    out[4] = tmp[1] * src[1] + tmp[2] * src[2] + tmp[5] * src[3];
    out[4] -= tmp[0] * src[1] + tmp[3] * src[2] + tmp[4] * src[3];
    out[5] = tmp[0] * src[0] + tmp[7] * src[2] + tmp[8] * src[3];
    out[5] -= tmp[1] * src[0] + tmp[6] * src[2] + tmp[9] * src[3];
    out[6] = tmp[3] * src[0] + tmp[6] * src[1] + tmp[11] * src[3];
    out[6] -= tmp[2] * src[0] + tmp[7] * src[1] + tmp[10] * src[3];
    out[7] = tmp[4] * src[0] + tmp[9] * src[1] + tmp[10] * src[2];
    out[7] -= tmp[5] * src[0] + tmp[8] * src[1] + tmp[11] * src[2];
    tmp[0] = src[2] * src[7];
    tmp[1] = src[3] * src[6];
    tmp[2] = src[1] * src[7];
    tmp[3] = src[3] * src[5];
    tmp[4] = src[1] * src[6];
    tmp[5] = src[2] * src[5];
    tmp[6] = src[0] * src[7];
    tmp[7] = src[3] * src[4];
    tmp[8] = src[0] * src[6];
    tmp[9] = src[2] * src[4];
    tmp[10] = src[0] * src[5];
    tmp[11] = src[1] * src[4];
    out[8] = tmp[0] * src[13] + tmp[3] * src[14] + tmp[4] * src[15];
    out[8] -= tmp[1] * src[13] + tmp[2] * src[14] + tmp[5] * src[15];
    out[9] = tmp[1] * src[12] + tmp[6] * src[14] + tmp[9] * src[15];
    out[9] -= tmp[0] * src[12] + tmp[7] * src[14] + tmp[8] * src[15];
    out[10] = tmp[2] * src[12] + tmp[7] * src[13] + tmp[10] * src[15];
    out[10] -= tmp[3] * src[12] + tmp[6] * src[13] + tmp[11] * src[15];
    out[11] = tmp[5] * src[12] + tmp[8] * src[13] + tmp[11] * src[14];
    out[11] -= tmp[4] * src[12] + tmp[9] * src[13] + tmp[10] * src[14];
    out[12] = tmp[2] * src[10] + tmp[5] * src[11] + tmp[1] * src[9];
    out[12] -= tmp[4] * src[11] + tmp[0] * src[9] + tmp[3] * src[10];
    out[13] = tmp[8] * src[11] + tmp[0] * src[8] + tmp[7] * src[10];
    out[13] -= tmp[6] * src[10] + tmp[9] * src[11] + tmp[1] * src[8];
    out[14] = tmp[6] * src[9] + tmp[11] * src[11] + tmp[3] * src[8];
    out[14] -= tmp[10] * src[11] + tmp[2] * src[8] + tmp[7] * src[9];
    out[15] = tmp[10] * src[10] + tmp[4] * src[8] + tmp[9] * src[9];
    out[15] -= tmp[8] * src[9] + tmp[11] * src[10] + tmp[5] * src[8];
    let det = src[0] * out[0] + src[1] * out[1] + src[2] * out[2] + src[3] * out[3];
    let inv_det = 1.0 / det;
    for v in out.iter_mut() {
        *v *= inv_det;
    }
    unflat(&mut mat.m, &out);
}

/// `VuxCopyMatrix`.
pub fn vux_copy_matrix(dest: &mut VuMatrix, src: &VuMatrix) {
    *dest = *src;
}

/// `VuxApplyMatrix`.
pub fn vux_apply_matrix(m: &VuMatrix, v0: &VuVector, out: &mut VuVector) {
    out.x = m.m[0][0] * v0.x + m.m[1][0] * v0.y + m.m[2][0] * v0.z + m.m[3][0] * v0.w;
    out.y = m.m[0][1] * v0.x + m.m[1][1] * v0.y + m.m[2][1] * v0.z + m.m[3][1] * v0.w;
    out.z = m.m[0][2] * v0.x + m.m[1][2] * v0.y + m.m[2][2] * v0.z + m.m[3][2] * v0.w;
    out.w = m.m[0][3] * v0.x + m.m[1][3] * v0.y + m.m[2][3] * v0.z + m.m[3][3] * v0.w;
}

/// `VuxApplyRotMatrix` (rotation part only, w = 1).
pub fn vux_apply_rot_matrix(m: &VuMatrix, v0: &VuVector, out: &mut VuVector) {
    out.x = m.m[0][0] * v0.x + m.m[1][0] * v0.y + m.m[2][0] * v0.z;
    out.y = m.m[0][1] * v0.x + m.m[1][1] * v0.y + m.m[2][1] * v0.z;
    out.z = m.m[0][2] * v0.x + m.m[1][2] * v0.y + m.m[2][2] * v0.z;
    out.w = 1.0;
}

/// `VuxDotProduct`.
pub fn vux_dot_product(v0: &VuVector, v1: &VuVector) -> f32 {
    v0.x * v1.x + v0.y * v1.y + v0.z * v1.z
}

/// `VuxCrossProduct` (returns by value; w preserved from v0
/// upstream? upstream leaves ret.w uninitialized-ish (returns
/// the struct with w untouched from the local) — here w = 0).
pub fn vux_cross_product(v0: &VuVector, v1: &VuVector) -> VuVector {
    VuVector {
        x: v0.y * v1.z - v0.z * v1.y,
        y: v0.z * v1.x - v0.x * v1.z,
        z: v0.x * v1.y - v0.y * v1.x,
        w: 0.0,
    }
}

/// `VuxCrossProduct0`.
pub fn vux_cross_product0(v0: &VuVector, v1: &VuVector, out: &mut VuVector) {
    out.x = v0.y * v1.z - v0.z * v1.y;
    out.y = v0.z * v1.x - v0.x * v1.z;
    out.z = v0.x * v1.y - v0.y * v1.x;
}

/// `VuxVectorNormal`: normalize in place (all 4 components).
pub fn vux_vector_normal(v: &mut VuVector) {
    let m = sqrt(v.x * v.x + v.y * v.y + v.z * v.z + v.w * v.w);
    v.x /= m;
    v.y /= m;
    v.z /= m;
    v.w /= m;
}

/// `VuxVectorNormal0`: normalize `in` into `out`.
/// Deviation: upstream divides the (uninitialized) `out`
/// components; this port computes from `in` as intended.
pub fn vux_vector_normal0(v_in: &VuVector, out: &mut VuVector) {
    *out = *v_in;
    vux_vector_normal(out);
}

/// `VuxApplyMatrixLS`: apply the global local-screen matrix.
pub fn vux_apply_matrix_ls(v0: &VuVector, out: &mut VuVector) {
    let m = unsafe { VU_LOCAL_SCREEN_MATRIX };
    vux_apply_matrix(&m, v0, out);
}

/// `VuxApplyRotMatrixLS`.
pub fn vux_apply_rot_matrix_ls(v0: &VuVector, out: &mut VuVector) {
    let m = unsafe { VU_LOCAL_SCREEN_MATRIX };
    vux_apply_rot_matrix(&m, v0, out);
}

/// `VuxMakeLocalScreenMatrix`: `out = world * view`.
pub fn vux_make_local_screen_matrix(out: &mut VuMatrix, world: &VuMatrix, view: &VuMatrix) {
    vux_mul_matrix(world, view, out);
}

/// `VuxMakeLocalScreenMatrix2`: `out = (world * view) * projection`.
pub fn vux_make_local_screen_matrix2(
    out: &mut VuMatrix,
    world: &VuMatrix,
    view: &VuMatrix,
    projection: &VuMatrix,
) {
    let mut work = IDENTITY;
    vux_mul_matrix(world, view, &mut work);
    vux_mul_matrix(&work, projection, out);
}

/// `VuxMakeViewMatrix`: inverse of (rot * trans * scale).
pub fn vux_make_view_matrix(out: &mut VuMatrix, rot: &VuVector, pos: &VuVector, scale: &VuVector) {
    let mut work = IDENTITY;
    vux_rot_matrix(&mut work, rot);
    vux_trans_matrix(&mut work, pos);
    vux_scale_matrix(&mut work, scale);
    vux_inverse_matrix(&work, out);
}

/// `VuxMakeLookAtViewMatrix`: upstream look-at (already inverted).
pub fn vux_make_look_at_view_matrix(
    out: &mut VuMatrix,
    eye: &VuVector,
    target: &VuVector,
    up: &VuVector,
) {
    let mut zaxis = VuVector {
        x: target.x - eye.x,
        y: target.y - eye.y,
        z: target.z - eye.z,
        w: 0.0,
    };
    vux_vector_normal(&mut zaxis);
    let mut xaxis = vux_cross_product(up, &zaxis);
    vux_vector_normal(&mut xaxis);
    let yaxis = vux_cross_product(&zaxis, &xaxis);
    out.m[0] = [xaxis.x, yaxis.x, zaxis.x, 0.0];
    out.m[1] = [xaxis.y, yaxis.y, zaxis.y, 0.0];
    out.m[2] = [xaxis.z, yaxis.z, zaxis.z, 0.0];
    out.m[3] = [
        -vux_dot_product(&xaxis, eye),
        -vux_dot_product(&yaxis, eye),
        -vux_dot_product(&zaxis, eye),
        1.0,
    ];
}

/// `VuxMakeProjectionMatrix`.
pub fn vux_make_projection_matrix(
    proj: &mut VuMatrix,
    near_plane_w: f32,
    near_plane_h: f32,
    near_plane_z: f32,
    far_plane_z: f32,
) {
    vux_id_matrix(proj);
    proj.m[0][0] = near_plane_z / near_plane_w;
    proj.m[1][1] = near_plane_z / near_plane_h;
    proj.m[2][2] = far_plane_z / (far_plane_z - near_plane_z);
    proj.m[2][3] = 1.0;
    proj.m[3][2] = near_plane_z * far_plane_z / (near_plane_z - far_plane_z);
}

/// `VuxUpdateLocalScreenMatrix`: rebuild the global
/// local-screen matrix from world/view[/projection].
pub fn vux_update_local_screen_matrix() {
    let mut lsm = IDENTITY;
    unsafe {
        if VU_PROJECTION_TYPE == 0 {
            vux_make_local_screen_matrix(&mut lsm, &VU_WORLD_MATRIX, &VU_VIEW_MATRIX);
        } else {
            vux_make_local_screen_matrix2(
                &mut lsm,
                &VU_WORLD_MATRIX,
                &VU_VIEW_MATRIX,
                &VU_PRJECTION_MATRIX,
            );
        }
        VU_LOCAL_SCREEN_MATRIX = lsm;
    }
}

/// `VuxRotTrans`: transform by the local-screen matrix.
pub fn vux_rot_trans(v0: &VuVector, out: &mut VuVector) {
    vux_apply_matrix_ls(v0, out);
}

/// `VuxRotTrans3`.
pub fn vux_rot_trans3(
    v0: &VuVector,
    v1: &VuVector,
    v2: &VuVector,
    tv0: &mut VuVector,
    tv1: &mut VuVector,
    tv2: &mut VuVector,
) {
    vux_apply_matrix_ls(v0, tv0);
    vux_apply_matrix_ls(v1, tv1);
    vux_apply_matrix_ls(v2, tv2);
}

/// `VuxRotTransN`.
pub fn vux_rot_trans_n(verts: &[VuVector], tverts: &mut [VuVector]) {
    for (v, tv) in verts.iter().zip(tverts.iter_mut()) {
        vux_apply_matrix_ls(v, tv);
    }
}

fn pers_one(v0: &VuVector, sxyz0: &mut VuSxyz) {
    unsafe {
        if VU_PROJECTION_TYPE == 0 {
            sxyz0.x = ftoi4(VU_PROJECTION * v0.x / v0.z + VU_OFFSET_X as f32);
            sxyz0.y = ftoi4(-(VU_PROJECTION * v0.y / v0.z) + VU_OFFSET_Y as f32);
            sxyz0.z = 0x00ff_ffffu32.wrapping_sub((v0.z as i16) as i32 as u32);
        } else {
            sxyz0.x = ftoi4((v0.x / v0.w) * VU_NEAR_PLANE_W + VU_OFFSET_X as f32);
            sxyz0.y = ftoi4(-((v0.y / v0.w) * VU_NEAR_PLANE_H) + VU_OFFSET_Y as f32);
            sxyz0.z = (-(v0.z / v0.w) * 0xffff as f32) as i32 as u32;
        }
    }
}

/// `VuxPers`: perspective-divide one vector to screen coords.
pub fn vux_pers(v0: &VuVector, sxyz0: &mut VuSxyz) {
    pers_one(v0, sxyz0);
}

/// `VuxPers3`.
pub fn vux_pers3(
    v0: &VuVector,
    v1: &VuVector,
    v2: &VuVector,
    sxyz0: &mut VuSxyz,
    sxyz1: &mut VuSxyz,
    sxyz2: &mut VuSxyz,
) {
    pers_one(v0, sxyz0);
    pers_one(v1, sxyz1);
    pers_one(v2, sxyz2);
}

/// `VuxPersN`.
pub fn vux_pers_n(verts: &[VuVector], sxyz: &mut [VuSxyz]) {
    for (v, s) in verts.iter().zip(sxyz.iter_mut()) {
        pers_one(v, s);
    }
}

/// `VuxPersClip3`: perspective-divide + signed-area clip test.
pub fn vux_pers_clip3(
    v0: &VuVector,
    v1: &VuVector,
    v2: &VuVector,
    sxyz0: &mut VuSxyz,
    sxyz1: &mut VuSxyz,
    sxyz2: &mut VuSxyz,
) -> i32 {
    vux_pers3(v0, v1, v2, sxyz0, sxyz1, sxyz2);
    vux_clip_sxyz(sxyz0, sxyz1, sxyz2)
}

/// `VuxRotTransPers`: rotate/translate then perspective-divide;
/// returns the transformed z.
pub fn vux_rot_trans_pers(v0: &VuVector, sxyz0: &mut VuSxyz) -> f32 {
    let mut tv0 = VuVector::default();
    vux_rot_trans(v0, &mut tv0);
    vux_pers(&tv0, sxyz0);
    tv0.z
}

/// `VuxRotTransPers3`: returns v0's transformed z (upstream).
pub fn vux_rot_trans_pers3(
    v0: &VuVector,
    v1: &VuVector,
    v2: &VuVector,
    sxyz0: &mut VuSxyz,
    sxyz1: &mut VuSxyz,
    sxyz2: &mut VuSxyz,
) -> f32 {
    let (mut tv0, mut tv1, mut tv2) = (
        VuVector::default(),
        VuVector::default(),
        VuVector::default(),
    );
    vux_rot_trans3(v0, v1, v2, &mut tv0, &mut tv1, &mut tv2);
    vux_pers3(&tv0, &tv1, &tv2, sxyz0, sxyz1, sxyz2);
    tv0.z
}

/// `VuxRotTransPersN`.
pub fn vux_rot_trans_pers_n(verts: &[VuVector], sxyz: &mut [VuSxyz]) {
    for (v, s) in verts.iter().zip(sxyz.iter_mut()) {
        let _ = vux_rot_trans_pers(v, s);
    }
}

/// `VuxRotTransPersClip3`.
pub fn vux_rot_trans_pers_clip3(
    v0: &VuVector,
    v1: &VuVector,
    v2: &VuVector,
    sxyz0: &mut VuSxyz,
    sxyz1: &mut VuSxyz,
    sxyz2: &mut VuSxyz,
) -> i32 {
    let (mut tv0, mut tv1, mut tv2) = (
        VuVector::default(),
        VuVector::default(),
        VuVector::default(),
    );
    vux_rot_trans3(v0, v1, v2, &mut tv0, &mut tv1, &mut tv2);
    vux_pers3(&tv0, &tv1, &tv2, sxyz0, sxyz1, sxyz2);
    vux_clip_sxyz(sxyz0, sxyz1, sxyz2)
}

/// `VuxClipSxyz`: signed 2D area test of a screen triangle.
pub fn vux_clip_sxyz(sxyz0: &VuSxyz, sxyz1: &VuSxyz, sxyz2: &VuSxyz) -> i32 {
    (sxyz1.x as i32 - sxyz0.x as i32) * (sxyz2.y as i32 - sxyz0.y as i32)
        - (sxyz2.x as i32 - sxyz0.x as i32) * (sxyz1.y as i32 - sxyz0.y as i32)
}

/// `VuxClipW`: upstream stub (always 0).
pub fn vux_clip_w(_tv0: &VuVector) -> i32 {
    0
}

/// `VuxLightNormal`: flat lighting of `col0` by `normal`
/// against a `VU_FLAT_LIGHT` (any other type: ambient only).
pub fn vux_light_normal(
    normal: &VuVector,
    col0: &VuCvector,
    light: *const VuFlatLight,
    light_type: u32,
    out0: &mut VuCvector,
) -> i32 {
    let c0 = VuFcvector {
        r: col0.r as f32 * 0.0078125,
        g: col0.g as f32 * 0.0078125,
        b: col0.b as f32 * 0.0078125,
        a: 0.0,
    };
    let ambient = unsafe { VU_LIGHT_AMBIENT };
    let final_c = if light_type == VU_LIGHT_TYPE_FLAT {
        let f = unsafe { &*light };
        let mut dot = -vux_dot_product(normal, &f.direction);
        if dot < 0.0 {
            dot = 0.0;
        }
        VuFcvector {
            r: ambient.r + c0.r * dot * f.color.r,
            g: ambient.g + c0.g * dot * f.color.g,
            b: ambient.b + c0.b * dot * f.color.b,
            a: 0.0,
        }
    } else {
        VuFcvector {
            r: ambient.r + c0.r,
            g: ambient.g + c0.g,
            b: ambient.b + c0.b,
            a: 0.0,
        }
    };
    out0.r = (final_c.r * 128.0) as u8;
    out0.g = (final_c.g * 128.0) as u8;
    out0.b = (final_c.b * 128.0) as u8;
    out0.a = 0x80;
    out0.q = 1.0;
    0
}

// ---------- Vu0 hardware-named entry points (vuhw.c) ----------
// Software equivalents with identical math (see module docs).

/// `Vu0IdMatrix`.
pub fn vu0_id_matrix(m: &mut VuMatrix) {
    vux_id_matrix(m);
}

/// `Vu0ResetMatrix`.
pub fn vu0_reset_matrix(m: &mut VuMatrix) {
    vux_reset_matrix(m);
}

/// `Vu0TransMatrix`.
pub fn vu0_trans_matrix(m: &mut VuMatrix, t: &VuVector) {
    vux_trans_matrix(m, t);
}

/// `Vu0TransMatrixXYZ`.
pub fn vu0_trans_matrix_xyz(m: &mut VuMatrix, x: f32, y: f32, z: f32) {
    vux_trans_matrix_xyz(m, x, y, z);
}

/// `Vu0ScaleMatrix`.
pub fn vu0_scale_matrix(m: &mut VuMatrix, s: &VuVector) {
    vux_scale_matrix(m, s);
}

/// `Vu0ScaleMatrixXYZ`.
pub fn vu0_scale_matrix_xyz(m: &mut VuMatrix, x: f32, y: f32, z: f32) {
    vux_scale_matrix_xyz(m, x, y, z);
}

/// `Vu0MulMatrix`.
pub fn vu0_mul_matrix(m0: &VuMatrix, m1: &VuMatrix, out: &mut VuMatrix) {
    vux_mul_matrix(m0, m1, out);
}

/// `Vu0InverseMatrix`.
pub fn vu0_inverse_matrix(in_m: &VuMatrix, out: &mut VuMatrix) {
    vux_inverse_matrix(in_m, out);
}

/// `Vu0ApplyMatrix`.
pub fn vu0_apply_matrix(m: &VuMatrix, v0: &VuVector, out: &mut VuVector) {
    vux_apply_matrix(m, v0, out);
}

/// `Vu0ApplyRotMatrix`.
pub fn vu0_apply_rot_matrix(m: &VuMatrix, v0: &VuVector, out: &mut VuVector) {
    vux_apply_rot_matrix(m, v0, out);
}

/// `Vu0CopyMatrix`.
pub fn vu0_copy_matrix(dest: &mut VuMatrix, src: &VuMatrix) {
    vux_copy_matrix(dest, src);
}

/// `Vu0DotProduct`.
pub fn vu0_dot_product(v0: &VuVector, v1: &VuVector) -> f32 {
    vux_dot_product(v0, v1)
}
