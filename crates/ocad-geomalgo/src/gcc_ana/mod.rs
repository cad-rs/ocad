//! The reference's tangency solvers (WP0.5): bisector families
//! ([`bisec`]), the analytic 2D intersections they need
//! ([`int_ana2d`]), and the Apollonius solver
//! ([`circ_2d_3_tan`]).

pub mod bisec;
pub mod circ_2d_3_tan;
pub mod int_ana2d;

pub use bisec::Bisec;
pub use circ_2d_3_tan::{
    Circ2d3Tan, Circ2d3TanSolution, Tangency, three_circles, three_lines, two_circles_line,
    two_circles_point, two_lines_point,
};
pub use circ_2d_3_tan::{
    GccPosition as Circ2d3TanPosition, QualifiedCirc, QualifiedLin, line_point_point,
};
pub use circ_2d_3_tan::{circle_line_line, circle_line_point, circle_point_point, three_points};
