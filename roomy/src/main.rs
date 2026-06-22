use std::collections::HashMap;

use anyhow::{Result, bail};
use csv::ReaderBuilder;
use nalgebra::{DMatrix, Point2, Rotation2, Vector2};
use structs::*;

const POINT_WEIGHT: f64 = 0.1;

mod mapping;

fn main() -> Result<()> {
    let mut reader = ReaderBuilder::new()
        .has_headers(false)
        .from_path("../generator/records.csv")?;
    let records: std::result::Result<Vec<Record>, csv::Error> =
        reader.deserialize::<Record>().collect();

    let records = records?;

    let mut points: Vec<Point2<f64>> = vec![];

    for record in records {
        points.push(record_to_point(&record));
    }

    dbg!(&points);

    let grid = points_to_grid(&points);

    dbg!(&grid);

    Ok(())
}

fn record_to_point(record: &Record) -> Point2<f64> {
    let cart_pos = Point2::new(record.cart_pos.0, record.cart_pos.1);
    let cart_rot = Rotation2::new(record.cart_rot);

    let distance: Vector2<f64> = (cart_rot * Vector2::new(1.0, 0.0)) * record.distance;

    Point2::from(distance + Vector2::from(cart_pos.coords))
}

fn points_to_grid(points: &Vec<Point2<f64>>) -> Grid {
    let mut grid = Grid::new(0.5, HashMap::new());

    for point in points {
        let coords = (
            (point.x / grid.resolution) as i32,
            (point.y / grid.resolution) as i32,
        );
        grid.strengths.insert(
            coords,
            grid.strengths.get(&coords).unwrap_or(&0.0) + POINT_WEIGHT,
        );
    }

    grid
}

#[derive(Debug)]
struct Grid {
    pub resolution: f64,
    pub strengths: HashMap<(i32, i32), f64>,
}

impl Grid {
    fn new(resolution: f64, strengths: HashMap<(i32, i32), f64>) -> Self {
        Grid {
            resolution: resolution,
            strengths: strengths,
        }
    }
}
