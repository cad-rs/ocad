//! Cuts that were once refused: a section was dropped or a face put on the
//! wrong side, or the halves did not weigh what the whole did.
#![allow(clippy::unwrap_used, clippy::excessive_precision)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid};
use ocad_build::transformed_body;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Keep, SliceTool, boolean_with_builder, slice};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn block(x: f64, y: f64, z: f64) -> Body {
    box_solid([-x / 2.0, -y / 2.0, 0.0], x, y, z).unwrap()
}

/// `body` turned by the matrix whose columns are given, then moved.
fn placed(body: &Body, columns: [f64; 9], at: [f64; 3]) -> Body {
    let turn = Matrix3::from_column_slice(&columns);
    transformed_body(body, &Rigid3::new(turn, Vector3::from(at)))
}

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|solid| ocad_topoalgo::solid_volume(body, SolidId(solid), &T).unwrap())
        .sum()
}

fn halves_make_the_whole(body: &Body, origin: [f64; 3], normal: [f64; 3]) {
    let tool = SliceTool::Plane {
        origin: Point3::from(origin),
        normal: Vector3::from(normal),
    };
    let halves = slice(body, tool, Keep::Both, &T).unwrap();
    let (front, behind) = (
        volume(&halves.front.unwrap()),
        volume(&halves.behind.unwrap()),
    );
    let whole = volume(body);
    assert!(front > 1.0 && behind > 1.0, "{front} and {behind}");
    assert!(
        (front + behind - whole).abs() < 1.0e-7 * whole,
        "{front} and {behind} of {whole}"
    );
}

/// The ball's rim arc runs past three half turns.
#[test]
fn a_plane_cuts_a_rim_that_begins_a_turn_late() {
    let (a, b) = (
        placed(
            &sphere_solid(1.6666962872491966).unwrap(),
            [
                0.9460240695281323,
                0.20334597949069985,
                -0.2523665439363929,
                -0.31145854568208975,
                0.3550874821374762,
                -0.8814229713088179,
                -0.08962161678428408,
                0.9124490630463903,
                0.3992551479326666,
            ],
            [
                -0.028290578144337695,
                0.015552772858293809,
                0.15258839212644978,
            ],
        ),
        placed(
            &block(2.3701217752483985, 4.787574162977334, 4.6633062226768605),
            [
                0.9551633881309196,
                0.2455453357659819,
                0.16543998929470877,
                -0.15232478646617179,
                0.8866825903045666,
                -0.43656745581733325,
                -0.2538898607709597,
                0.3917926392038974,
                0.8843293879903278,
            ],
            [0.7054668676470636, -0.985587604514091, -1.972057223250514],
        ),
    );
    let body = boolean_with_builder(BoolOp::Common, &a, &b, &T).unwrap();
    halves_make_the_whole(
        &body,
        [
            -0.009609350697271252,
            0.0916204653558947,
            -0.3011512826376459,
        ],
        [
            0.030512988171355292,
            -0.29092643860446754,
            0.9562587332274544,
        ],
    );
}

/// The cone's loop reaches its apex before it goes round.
#[test]
fn a_plane_cuts_a_cone_whose_loop_turns_after_its_apex() {
    let (a, b) = (
        placed(
            &block(2.6064561355430818, 3.52224848989883, 2.69655772763514),
            [
                0.29482704901901446,
                -0.9260090517213935,
                0.23576311691353485,
                -0.25602278629543823,
                0.1611575997654156,
                0.9531424662322892,
                -0.9206135693461508,
                -0.34137291071187176,
                -0.18956579799068285,
            ],
            [1.0832100262394337, 0.17130776354594635, 0.3314565536131988],
        ),
        placed(
            &cone_solid(3.16160459515993, 0.0, 4.022492143202332).unwrap(),
            [
                0.7076780929629343,
                0.667521312630844,
                0.23153188532886648,
                -0.12415858221487985,
                -0.20510850623869145,
                0.9708321930853567,
                0.6955403390190502,
                -0.7157833456096387,
                -0.062272296771012065,
            ],
            [-1.8851907859684405, 1.8259613215729757, 0.14986769857717136],
        ),
    );
    let body = boolean_with_builder(BoolOp::Cut, &a, &b, &T).unwrap();
    halves_make_the_whole(
        &body,
        [-0.8648149025340308, -0.352011312954537, 0.5458782588389014],
        [0.799590054216191, 0.3254624128068319, -0.5047077996707642],
    );
}

/// The wall's outer contour is no hole of its own cells.
#[test]
fn a_plane_cuts_a_cone_with_a_hole_in_its_wall() {
    let (a, b) = (
        placed(
            &cone_solid(2.743333306537753, 0.0, 4.112870632373893).unwrap(),
            [
                -0.7274361261608918,
                0.5608601532863529,
                -0.395313256559458,
                0.5972444879053769,
                0.8011743590246241,
                0.037665210846713634,
                0.337839760867011,
                -0.20869962840669376,
                -0.9177738071443468,
            ],
            [-0.8837334897647702, 0.3388200158096326, 1.8093504211706897],
        ),
        placed(
            &cylinder_solid(1.169823955876331, 5.3420678571487255).unwrap(),
            [
                -0.09549105042330296,
                -0.4599876198222811,
                -0.8827756503774257,
                0.17806042471702202,
                0.8646315795253454,
                -0.4697943346157978,
                0.9793752827382606,
                -0.20204856173142896,
                -0.0006589868079074079,
            ],
            [
                -3.7775198931321228,
                -0.4268936198891261,
                -0.4564586380368272,
            ],
        ),
    );
    let body = boolean_with_builder(BoolOp::Cut, &a, &b, &T).unwrap();
    halves_make_the_whole(
        &body,
        [
            1.0370566740261558,
            -0.016487370276388632,
            0.09212508004091308,
        ],
        [
            -0.9959526576355419,
            0.015833888981631825,
            -0.08847367805408897,
        ],
    );
}

/// The section turns sharply beside the ball's pole.
#[test]
fn a_ball_whose_section_passes_a_pole_is_cut() {
    let (a, b) = (
        placed(
            &cylinder_solid(2.9493206153463207, 4.867459041114311).unwrap(),
            [
                -0.9587731647839377,
                -0.016047923942995618,
                -0.2837190205596235,
                0.2708499336543422,
                -0.3537219329730352,
                -0.8952771121687731,
                -0.08599030136957717,
                -0.9352129480877279,
                0.3434856762652992,
            ],
            [
                -0.22459952062586785,
                2.1277741496100258,
                -0.8921223958562163,
            ],
        ),
        placed(
            &sphere_solid(2.694270550827669).unwrap(),
            [
                0.00498885501019357,
                0.21764314646371746,
                0.9760156618226269,
                -0.39623528948893555,
                0.8965671227357801,
                -0.19790146485790439,
                -0.9181354511668237,
                -0.3857445465935426,
                0.09071073852656912,
            ],
            [0.1236957482016713, 0.9522121577739815, 0.18946100243040034],
        ),
    );
    let parts = [BoolOp::Common, BoolOp::Cut]
        .map(|op| volume(&boolean_with_builder(op, &a, &b, &T).unwrap()));
    let whole = volume(&a);
    assert!(parts[0] > 1.0 && parts[1] > 1.0, "{parts:?}");
    assert!(
        (parts[0] + parts[1] - whole).abs() < 1.0e-6 * whole,
        "{parts:?} of {whole}"
    );
}

/// A rim passes near the antipode of the direction its area is measured from.
#[test]
fn the_halves_of_a_rounded_post_weigh_what_it_does() {
    let (a, b) = (
        placed(
            &cylinder_solid(2.8808545289713137, 4.14465268204127).unwrap(),
            [
                0.6476922493971585,
                0.12319993949497293,
                0.7518753387226397,
                0.6271683694446424,
                0.4741235706022612,
                -0.617953619754356,
                -0.4326136688073986,
                0.8717962002141313,
                0.22981905676685022,
            ],
            [0.8315474554623279, -1.7717279189090287, -0.7990733738369722],
        ),
        placed(
            &sphere_solid(3.102278474570908).unwrap(),
            [
                0.7924264163145954,
                -0.608538599025695,
                -0.04172706822497859,
                0.6086346844868499,
                0.7843227508266419,
                0.12000684720182472,
                -0.04030130973554289,
                -0.1204931368650263,
                0.9918957648876348,
            ],
            [
                0.04423700324001409,
                0.04007739580226245,
                -0.05711370033113054,
            ],
        ),
    );
    let body = boolean_with_builder(BoolOp::Common, &a, &b, &T).unwrap();
    halves_make_the_whole(
        &body,
        [-0.9690212741830956, 0.09972896563520596, 0.5114296600919557],
        [
            -0.8807434239180132,
            0.09064365561158641,
            0.46483841162552725,
        ],
    );
}
