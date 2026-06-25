use std::collections::HashMap;

use anyhow::{Result, bail};
use csv::ReaderBuilder;
use nalgebra::{DMatrix, Point2, Rotation2, Vector2};
use rplidar_drv::{self, Channel, Result as LidarResult, RplidarDevice, RplidarHostProtocol};
use serialport::SerialPort;
use structs::*;

use crate::mapping::{Beam, OccupancyGrid2D, Pose2d, RESOLUTION_M};

const POINT_WEIGHT: f64 = 0.1;

mod mapping;

fn start_lidar() -> RplidarDevice<dyn SerialPort> {
    let mut serial_port = serialport::new("/dev/whatever", 9600)
        .open()
        .expect("failed to open port"); //TODO
    let channel = Channel::new(RplidarHostProtocol::new(), serial_port);
    let rplidar_device = RplidarDevice::new(channel);

    rplidar_device
}

fn lidar_main() -> Result<()> {
    let mut lidar = start_lidar();
    let info = lidar.get_device_info().expect("device info check failed");
    let health = lidar
        .get_device_health()
        .expect("device health check failed");

    let scan_mode = lidar.start_scan().expect("failed to start scan");
    let scan = lidar.grab_scan().expect("failed to start scan");

    for scan_point in scan {
        dbg!(scan_point.angle().to_string() + &scan_point.distance().to_string());
    }

    Ok(())
}

fn occupancy_grid_main() {
    let mut grid = OccupancyGrid2D::new(RESOLUTION_M);

    let pose = Pose2d {
        x: 2.0,
        y: 1.5,
        yaw: 0.25,
    };
    let beams = vec![
        Beam {
            angle_rad: -0.5,
            distance_m: 3.2,
            valid_hit: true,
        },
        Beam {
            angle_rad: 0.0,
            distance_m: 4.0,
            valid_hit: true,
        },
        Beam {
            angle_rad: 0.5,
            distance_m: 8.0,
            valid_hit: false,
        },
    ];

    grid.insert_scan(pose, &beams, 8.0);
    grid.prune_near_unknown(0.05);

    println!("mapped cells: {}", grid.log_odds.len());
    println!("occupied cells: {}", grid.occupied_cells().len());
}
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

fn ray_endpoint_world(
    robot_pos: Point2<f64>,
    robot_theta: f64,
    beam_angle_robot: f64,
    range: f64,
) -> Point2<f64> {
    let dir_robot = Vector2::new(beam_angle_robot.cos(), beam_angle_robot.sin());
    let dir_world = Rotation2::new(robot_theta) * dir_robot;
    robot_pos + dir_world * range
}
