//! math3d sample: known-result checks against `prussia_math3d`
//! (ps2sdk `ee/math3d` conventions): identity/rotation/translation
//! application, frustum construction, rigid inverse, the
//! lights/colours/vertices pipeline, and triangle normals.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_math3d::{
    calculate_colours, calculate_lights, calculate_normals, calculate_vertices,
    create_local_screen, create_local_world, create_view_screen, create_world_view, LightType,
    Matrix, Vector,
};

fn approx(a: f32, b: f32) -> bool {
    (a - b).abs() < 1e-3
}

fn vec_approx(a: &Vector, b: &Vector) -> bool {
    (0..4).all(|i| approx(a.0[i], b.0[i]))
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[math3d] start");
    let mut ok = true;
    let mut check = |name: &str, good: bool, ok: &mut bool| {
        let _ = writeln!(out, "[math3d] {}: {}", name, if good { "ok" } else { "FAIL" });
        *ok &= good;
    };

    // Identity apply.
    let v = Vector::new(1.0, 2.0, 3.0, 1.0);
    check("identity", vec_approx(&v.apply(&Matrix::identity()), &v), &mut ok);

    // Rotate Z by +90 degrees: (1,0,0) -> (0,1,0).
    let rot = Matrix::identity().rotate(&Vector::new(0.0, 0.0, 1.5707963, 1.0));
    check(
        "rotate_z90",
        vec_approx(
            &Vector::new(1.0, 0.0, 0.0, 1.0).apply(&rot),
            &Vector::new(0.0, 1.0, 0.0, 1.0),
        ),
        &mut ok,
    );

    // Local world: rotation zero, translation (10,20,30).
    let lw = create_local_world(
        &Vector::new(10.0, 20.0, 30.0, 1.0),
        &Vector::new(0.0, 0.0, 0.0, 1.0),
    );
    check(
        "local_world_translate",
        vec_approx(
            &Vector::new(1.0, 2.0, 3.0, 99.0).apply(&lw),
            &Vector::new(11.0, 22.0, 33.0, 1.0),
        ),
        &mut ok,
    );

    // World view inverse direction: camera at (10,0,0) unrotated
    // maps world point (11,0,0) back to (1,0,0).
    let wv = create_world_view(
        &Vector::new(10.0, 0.0, 0.0, 1.0),
        &Vector::new(0.0, 0.0, 0.0, 1.0),
    );
    check(
        "world_view",
        vec_approx(
            &Vector::new(11.0, 0.0, 0.0, 1.0).apply(&wv),
            &Vector::new(1.0, 0.0, 0.0, 1.0),
        ),
        &mut ok,
    );

    // Frustum: near=1, far=11, symmetric box -> m[0]=m[5]=1/... check fields.
    let vs = create_view_screen(1.0, -1.0, 1.0, -1.0, 1.0, 1.0, 11.0);
    check(
        "view_screen",
        approx(vs.0[0], 1.0) && approx(vs.0[5], 1.0) && approx(vs.0[11], -1.0) && approx(vs.0[15], 0.0),
        &mut ok,
    );

    // Rigid inverse: M * M^-1 == I (spot-check diagonal).
    let m = create_local_world(
        &Vector::new(3.0, -2.0, 5.0, 1.0),
        &Vector::new(0.3, -0.2, 0.1, 1.0),
    );
    let prod = m.multiply(&m.inverse());
    let ident = Matrix::identity();
    check(
        "inverse",
        (0..16).all(|i| approx(prod.0[i], ident.0[i])),
        &mut ok,
    );

    // Lights pipeline: normal +z, directional from -z, red light.
    let normals = [Vector::new(0.0, 0.0, 1.0, 1.0)];
    let dirs = [Vector::new(0.0, 0.0, -1.0, 1.0)];
    let cols = [Vector::new(1.0, 0.0, 0.0, 1.0)];
    let types = [LightType::Directional];
    let mut lights = [Vector::ZERO];
    calculate_lights(&mut lights, &normals, &dirs, &cols, &types);
    check("lights", vec_approx(&lights[0], &Vector::new(1.0, 0.0, 0.0, 1.0)), &mut ok);

    let base_cols = [Vector::new(0.5, 0.5, 0.5, 1.0)];
    let mut shaded = [Vector::ZERO];
    calculate_colours(&mut shaded, &base_cols, &lights);
    check("colours", vec_approx(&shaded[0], &Vector::new(0.5, 0.0, 0.0, 1.0)), &mut ok);

    // Normals through identity light matrix + w divide.
    let mut nn = [Vector::ZERO];
    calculate_normals(&mut nn, &normals, &Matrix::identity());
    check("normals", vec_approx(&nn[0], &normals[0]), &mut ok);

    // Vertices through identity local-screen.
    let ls = create_local_screen(&Matrix::identity(), &Matrix::identity(), &Matrix::identity());
    let verts = [Vector::new(0.5, -0.5, 0.0, 1.0)];
    let mut outv = [Vector::ZERO];
    calculate_vertices(&mut outv, &verts, &ls);
    check("vertices", vec_approx(&outv[0], &verts[0]), &mut ok);

    // Triangle normal of XY-plane triangle points +z.
    let n = Vector::triangle_normal(
        &Vector::new(0.0, 0.0, 0.0, 1.0),
        &Vector::new(1.0, 0.0, 0.0, 1.0),
        &Vector::new(0.0, 1.0, 0.0, 1.0),
    );
    check("triangle_normal", vec_approx(&n, &Vector::new(0.0, 0.0, 1.0, 0.0)), &mut ok);

    // Inner product / cross sanity.
    let a = Vector::new(1.0, 0.0, 0.0, 1.0);
    let b = Vector::new(0.0, 1.0, 0.0, 1.0);
    check("cross", vec_approx(&a.cross_product(&b), &Vector::new(0.0, 0.0, 1.0, 1.0)), &mut ok);
    check("inner", approx(a.inner_product(&a), 1.0), &mut ok);

    let _ = writeln!(out, "[math3d] {}", if ok { "OK" } else { "FAIL" });
    prussia_kernel::exit(if ok { 0 } else { 1 });
}
