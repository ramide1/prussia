//! libvux smoke sample: identity/rotation/translation matrix
//! composition, inverse round-trip, perspective divide and
//! flat lighting through the `prussia_gs::vux` software
//! surface. Prints the computed values (EEOut) for eyeball
//! verification against analytic expectations in the header.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_gs::vux::*;

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[vux] start");

    vu_init();

    // RotZ(0.5) applied to (1,0,0,1): x=cos(0.5)~0.878, y=-sin(0.5)~-0.479.
    let mut m = VuMatrix { m: [[0.0; 4]; 4] };
    vux_rot_matrix_xyz(&mut m, 0.0, 0.0, 0.5);
    let v = VuVector { x: 1.0, y: 0.0, z: 2.0, w: 1.0 };
    let mut o = VuVector::default();
    vux_apply_matrix(&m, &v, &mut o);
    let _ = writeln!(out, "[vux] rotZ.x={:.4} rotZ.y={:.4} (expect ~0.8776, ~-0.4794)", o.x, o.y);

    // Inverse round-trip: M * M^-1 applied to v gives v back.
    let mut inv = VuMatrix { m: [[0.0; 4]; 4] };
    vux_inverse_matrix(&m, &mut inv);
    let mut back = VuVector::default();
    vux_apply_matrix(&inv, &o, &mut back);
    let _ = writeln!(out, "[vux] inv2000 x={:.4} y={:.4} z={:.4} (expect 1, 0, 2)", back.x, back.y, back.z);

    // Local-screen transform + perspective: translate z by -1
    // in view space through the global matrices.
    let mut world = VuMatrix { m: [[0.0; 4]; 4] };
    vux_id_matrix(&mut world);
    let mut view = VuMatrix { m: [[0.0; 4]; 4] };
    vux_id_matrix(&mut view);
    vux_trans_matrix_xyz(&mut view, 0.0, 0.0, -1.0);
    vu_set_world_matrix(Some(&world));
    vu_set_view_matrix(Some(&view));
    vux_update_local_screen_matrix();
    let mut tv = VuVector::default();
    vux_rot_trans(&v, &mut tv);
    let mut sxyz = VuSxyz::default();
    vux_pers(&tv, &mut sxyz);
    // tv = (0.878, -0.479, 1); x=ftoi4(500*0.878/1 + 2048)=(2487)*16=39792ish
    let _ = writeln!(out, "[vux] pers x={} y={} z={}", sxyz.x, sxyz.y, sxyz.z);

    // Flat light: normal (0,0,1), light dir (0,0,-1) -> dot=1,
    // out = (ambient + col*dot*lightcol) * 128.
    let normal = VuVector { x: 0.0, y: 0.0, z: 1.0, w: 0.0 };
    let col = VuCvector { r: 128, g: 64, b: 32, a: 255, q: 1.0 };
    let light = VuFlatLight {
        direction: VuVector { x: 0.0, y: 0.0, z: -1.0, w: 0.0 },
        color: VuFcvector { r: 1.0, g: 1.0, b: 1.0, a: 1.0 },
    };
    let mut lout = VuCvector::default();
    vux_light_normal(&normal, &col, &light, VU_LIGHT_TYPE_FLAT, &mut lout);
    let _ = writeln!(out, "[vux] light r={} g={} b={} a={}", lout.r, lout.g, lout.b, lout.a);

    let _ = writeln!(out, "[vux] OK");
    prussia_kernel::exit(0);
}
