use nalgebra::{Point2, Rotation2};
use serde::{Deserialize, Serialize};

#[derive(Debug)]
pub struct Cart {
    pub cart_pos: Point2<f64>,
    pub cart_rot: Rotation2<f64>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct Record {
    pub cart_pos: (f64, f64),
    /// radians
    pub cart_rot: f64,
    pub distance: f64,
}

#[derive(Debug, Deserialize)]
pub struct Line(pub (f64, f64), pub (f64, f64));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_works() {
        let result = 4;
        assert_eq!(result, 4);
    }
}
