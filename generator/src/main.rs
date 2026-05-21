use anyhow::{Result, bail};
use csv::{Reader, ReaderBuilder, Trim, Writer, WriterBuilder};
use nalgebra::{Point2, Rotation2, Vector2};
use serde::{Deserialize, Serialize};
use structs::*;

fn main() -> Result<()> {
    let mut reader = ReaderBuilder::new()
        .has_headers(true)
        .trim(Trim::All)
        .from_path("./room.csv")?;

    let lines: std::result::Result<Vec<Line>, csv::Error> = reader.deserialize::<Line>().collect();

    let lines: Vec<Line> = lines?;
    dbg!(&lines);
    let mut poses: Vec<Cart> = vec![];

    let mut records: Vec<Record> = vec![];

    for deg in 0..360 {
        poses.push(Cart {
            cart_pos: Point2::new(0.0, 0.0),
            cart_rot: Rotation2::new((deg as f64).to_radians()),
        });
    }

    let mut point_writer = WriterBuilder::new()
        .has_headers(true)
        .from_path("./points.csv")?;

    for pose in poses {
        if let Some(distance) = raycast(
            &lines,
            (pose.cart_pos.x, pose.cart_pos.y),
            pose.cart_rot.angle(),
        ) {
            records.push(cart_to_record(&pose, distance));
            point_writer.serialize(record_to_point(&pose, distance))?;
        }
    }

    let mut writer = WriterBuilder::new()
        .has_headers(false)
        .from_path("./records.csv")?;
    for record in records {
        writer.serialize(&record)?;
    }

    Ok(())
}

fn record_to_point(cart: &Cart, distance: f64) -> (f64, f64) {
    let ray = Vector2::new(
        cart.cart_rot.angle().cos() * distance,
        cart.cart_rot.angle().sin() * distance,
    );

    let transformed = cart.cart_pos + ray;

    (transformed.x, transformed.y)
}

fn cart_to_record(cart: &Cart, distance: f64) -> Record {
    Record {
        cart_pos: (cart.cart_pos.x, cart.cart_pos.y),
        cart_rot: cart.cart_rot.angle(),
        distance: distance,
    }
}

/// returns distance
/// angle is radians
fn raycast(objects: &Vec<Line>, start_pos: (f64, f64), angle: f64) -> Option<f64> {
    let ray_dir = (angle.cos(), angle.sin());

    objects
        .into_iter()
        .filter_map(|line| intersect_ray_segment(start_pos, ray_dir, &line))
        .reduce(f64::min)
}

fn intersect_ray_segment(
    ray_origin: (f64, f64),
    ray_dir: (f64, f64),
    Line(seg_a, seg_b): &Line,
) -> Option<f64> {
    let segment = (seg_b.0 - seg_a.0, seg_b.1 - seg_a.1);

    let diff = (seg_a.0 - ray_origin.0, seg_a.1 - ray_origin.1);

    let denom = cross(ray_dir, segment);

    // Parallel (or nearly parallel)
    if denom.abs() < 1e-10 {
        return None;
    }

    let t = cross(diff, segment) / denom;
    let u = cross(diff, ray_dir) / denom;

    // Ray: t >= 0
    // Segment: 0 <= u <= 1
    if t >= 0.0 && (0.0..=1.0).contains(&u) {
        Some(t) // ray_dir is unit length → t is distance
    } else {
        None
    }
}

///cross product
fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
