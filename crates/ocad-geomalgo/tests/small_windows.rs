//! A section asked for where one surface is used only in a sliver.
#![allow(clippy::unwrap_used)]

use std::f64::consts::TAU;

use nalgebra::{Point3, Vector3};
use ocad_geom::{AnalyticSurface, Cone, Cylinder};
use ocad_geomalgo::{SurfacePairResult, intersect_analytic_in_with_heights};
use ocad_math::Tolerances;

#[test]
fn a_cylinder_meets_a_sliver_of_a_cone_in_either_order() {
    let t = Tolerances {
        linear: 3.0e-7,
        angular: 1.0e-12,
    };
    let cylinder = Cylinder::try_new(
        Point3::new(1.8837463205803782, 1.9550729960826831, -4.281592938351144),
        Vector3::new(-0.7487228239738323, -0.5142529764017825, 0.4182798215579584),
        Vector3::new(0.6628831969967633, -0.5808458299635721, 0.4724446940682891),
        Vector3::new(0.0, 0.6310007908678378, 0.7757821871660648),
        3.9304649000744507,
    );
    let cone = Cone::try_new(
        Point3::new(-18.65145991577902, -1.974129347013935, 4.262069180377701),
        Vector3::new(
            0.9904920023498509,
            -0.024440713764938195,
            -0.13538184808770914,
        ),
        Vector3::new(
            0.02421556516194045,
            0.9997012811388513,
            -0.0033098177030549117,
        ),
        Vector3::new(-0.13542230128332267, 0.0, -0.9907879694037112),
        0.14131579514949957,
    );
    let (a, b) = (
        AnalyticSurface::Cylinder(cylinder.unwrap()),
        AnalyticSurface::Cone(cone.unwrap()),
    );
    let of_a = Some((0.0, TAU, 0.0, 6.6602444800209515));
    let of_b = Some((
        6.283185307179583,
        6.300635570259561,
        21.76319364128505,
        21.802586739840287,
    ));
    // The search took billions of steps with the sliver second.
    let of = |found: Result<SurfacePairResult, _>| match found {
        Ok(SurfacePairResult::Curves(curves)) => curves.len(),
        _ => 0,
    };
    let there = intersect_analytic_in_with_heights(&a, &b, &t, of_a, of_b, (6.66, 0.0));
    let back = intersect_analytic_in_with_heights(&b, &a, &t, of_b, of_a, (0.0, 6.66));
    let (there, back) = (of(there), of(back));
    assert!(there > 0 && there == back, "{there} {back}");
}
