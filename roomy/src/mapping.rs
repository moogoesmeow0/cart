use nalgebra::{Point2, Rotation2, Vector2};
use std::collections::HashMap;

pub const RESOLUTION_M: f64 = 0.10; // meters per cell
const LOG_ODDS_HIT: f64 = 0.85; // occupied evidence
const LOG_ODDS_MISS: f64 = -0.40; // free evidence
const LOG_ODDS_MIN: f64 = -4.0;
const LOG_ODDS_MAX: f64 = 4.0;
const P_OCC_THRESHOLD: f64 = 0.60;

#[derive(Clone, Copy, Debug)]
pub struct Pose2d {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Beam {
    ///rel to forward
    pub angle_rad: f64,
    pub distance_m: f64,
    pub valid_hit: bool,
}

#[derive(Debug)]
pub struct OccupancyGrid2D {
    pub resolution: f64,
    pub log_odds: HashMap<(i32, i32), f64>,
}

impl OccupancyGrid2D {
    pub fn new(resolution: f64) -> Self {
        Self {
            resolution,
            log_odds: HashMap::new(),
        }
    }

    #[inline]
    pub fn world_to_cell(&self, p: Point2<f64>) -> (i32, i32) {
        let ix = (p.x / self.resolution).floor() as i32;
        let iy = (p.y / self.resolution).floor() as i32;
        (ix, iy)
    }

    #[inline]
    pub fn cell_center(&self, c: (i32, i32)) -> Point2<f64> {
        Point2::new(
            (c.0 as f64 + 0.5) * self.resolution,
            (c.1 as f64 + 0.5) * self.resolution,
        )
    }

    #[inline]
    fn add_log_odds(&mut self, c: (i32, i32), delta: f64) {
        let v = self.log_odds.entry(c).or_insert(0.0);
        *v = (*v + delta).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
    }

    pub fn prob(&self, c: (i32, i32)) -> f64 {
        let l = *self.log_odds.get(&c).unwrap_or(&0.0);
        1.0 / (1.0 + (-l).exp())
    }

    pub fn insert_scan(&mut self, pose: Pose2d, beams: &[Beam], max_range_m: f64) {
        let robot_world = Point2::new(pose.x, pose.y);
        let robot_cell = self.world_to_cell(robot_world);

        for b in beams {
            let range = if b.valid_hit {
                b.distance_m.min(max_range_m)
            } else {
                max_range_m
            };

            let global_angle = pose.yaw + b.angle_rad;
            let dir = Rotation2::new(global_angle) * Vector2::new(1.0, 0.0);
            let end_world = Point2::from(robot_world.coords + dir * range);
            let end_cell = self.world_to_cell(end_world);

            let ray_cells = bresenham(robot_cell, end_cell);

            if ray_cells.is_empty() {
                continue;
            }

            if b.valid_hit {
                for &c in &ray_cells[..ray_cells.len() - 1] {
                    self.add_log_odds(c, LOG_ODDS_MISS);
                }
                self.add_log_odds(*ray_cells.last().unwrap(), LOG_ODDS_HIT);
            } else {
                for c in ray_cells {
                    self.add_log_odds(c, LOG_ODDS_MISS);
                }
            }
        }
    }

    pub fn prune_near_unknown(&mut self, eps: f64) {
        self.log_odds.retain(|_, l| l.abs() > eps);
    }

    pub fn occupied_cells(&self) -> Vec<(i32, i32)> {
        self.log_odds
            .iter()
            .filter_map(|(c, _)| {
                if self.prob(*c) >= P_OCC_THRESHOLD {
                    Some(*c)
                } else {
                    None
                }
            })
            .collect()
    }
}

pub fn bresenham(start: (i32, i32), end: (i32, i32)) -> Vec<(i32, i32)> {
    let (mut x0, mut y0) = start;
    let (x1, y1) = end;

    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;

    let mut out = Vec::new();

    loop {
        out.push((x0, y0));
        if x0 == x1 && y0 == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x0 += sx;
        }
        if e2 <= dx {
            err += dx;
            y0 += sy;
        }
    }

    out
}

fn main() {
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
