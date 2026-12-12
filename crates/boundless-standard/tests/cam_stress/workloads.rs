use boundless_sdk::prelude::*;

/// Deterministic, typed CAM polyline fixture in XYZ millimeters.
pub struct Workload {
    pub name: &'static str,
    pub points: Vec<[Scalar; 3]>,
    pub blend_tolerance: Scalar,
    pub blend: bool,
    pub mixed_permissions: bool,
}

impl Workload {
    /**
     * Generate a closed circle with exact endpoint closure and optional blending.
     */
    pub fn circle(segments: usize, blend: bool, mixed_permissions: bool) -> Self {
        let points = (0..=segments)
            .map(|index| {
                if index == segments {
                    return [30.0, 0.0, 0.0];
                }
                let angle = std::f64::consts::TAU * index as Scalar / segments as Scalar;
                [30.0 * angle.cos(), 30.0 * angle.sin(), 0.0]
            })
            .collect();
        Self {
            name: if blend {
                "circle_blended"
            } else {
                "circle_exact"
            },
            points,
            blend_tolerance: 0.02,
            blend,
            mixed_permissions,
        }
    }

    /**
     * Generate a descending or rising spiral with changing radius and feed caps.
     */
    pub fn spiral(segments: usize, descending: bool) -> Self {
        let points = (0..=segments)
            .map(|index| {
                let progress = index as Scalar / segments as Scalar;
                let radius = if descending {
                    30.0 - 22.0 * progress
                } else {
                    8.0 + 22.0 * progress
                };
                let angle = std::f64::consts::TAU * (1.0 + 2.0 * progress);
                [
                    radius * angle.cos(),
                    radius * angle.sin(),
                    if descending {
                        6.0 * (1.0 - progress)
                    } else {
                        6.0 * progress
                    },
                ]
            })
            .collect();
        Self {
            name: if descending {
                "spiral_in_3d"
            } else {
                "spiral_out_3d"
            },
            points,
            blend_tolerance: 0.03,
            blend: true,
            mixed_permissions: true,
        }
    }

    /**
     * Generate a planar expanding spiral with a true stationary Z coordinate.
     */
    pub fn planar_spiral(segments: usize) -> Self {
        let points = (0..=segments)
            .map(|index| {
                let progress = index as Scalar / segments as Scalar;
                let radius = 4.0 + 24.0 * progress;
                let angle = std::f64::consts::TAU * (1.0 + 2.5 * progress);
                [radius * angle.cos(), radius * angle.sin(), 3.0]
            })
            .collect();
        Self {
            name: "spiral_out_planar",
            points,
            blend_tolerance: 0.025,
            blend: true,
            mixed_permissions: false,
        }
    }

    /**
     * Generate raster traversals with protected corners, reversals and stops.
     */
    pub fn raster(rows: usize) -> Self {
        let mut points = Vec::with_capacity(rows * 2 + 4);
        points.extend([[0.0, 0.0, 0.0], [80.0, 0.0, 0.0], [0.0, 0.0, 0.0]]);
        for row in 0..=rows {
            let y = (row + 1) as Scalar * 0.4;
            let x = if row % 2 == 0 { 0.0 } else { 80.0 };
            points.push([x, y, (row % 5) as Scalar * 0.1]);
            if row < rows {
                points.push([x, y + 0.1, ((row + 1) % 5) as Scalar * 0.1]);
            }
        }
        Self {
            name: "raster_mixed",
            points,
            blend_tolerance: 0.025,
            blend: true,
            mixed_permissions: true,
        }
    }

    /**
     * Generate connected XYZ surface passes with oblique changing slopes.
     */
    pub fn surface(segments: usize) -> Self {
        let points = (0..=segments)
            .map(|index| {
                let progress = index as Scalar / segments as Scalar;
                let x = 70.0 * progress;
                let y = 12.0 * (progress * 5.0 * std::f64::consts::PI).sin();
                let z = 2.5 * (progress * 3.0 * std::f64::consts::PI).cos();
                [x, y, z]
            })
            .collect();
        Self {
            name: "surface_xyz",
            points,
            blend_tolerance: 0.02,
            blend: true,
            mixed_permissions: false,
        }
    }

    /**
     * Generate alternating long and tiny segments with near reversals and feed changes.
     */
    pub fn adversarial(segments: usize) -> Self {
        let mut points = Vec::with_capacity(segments + 1);
        let (mut x, mut y) = (0.0, 0.0);
        points.push([x, y, 0.0]);
        for index in 0..segments {
            let length = if index % 4 == 0 {
                12.0
            } else if index % 4 == 1 {
                1e-4
            } else {
                0.03
            };
            let direction = match index % 6 {
                0 => 0.0,
                1 => 0.01,
                2 => std::f64::consts::PI - 0.015,
                3 => std::f64::consts::PI + 0.01,
                4 => std::f64::consts::FRAC_PI_2,
                _ => 0.2,
            };
            x += length * direction.cos();
            y += length * direction.sin();
            points.push([x, y, (index % 3) as Scalar * 1e-4]);
        }
        Self {
            name: "adversarial_short_chain",
            points,
            blend_tolerance: 0.01,
            blend: true,
            mixed_permissions: true,
        }
    }

    /**
     * Convert fixture points to SDK motion blocks with deterministic typed modes.
     */
    pub fn blocks(&self, axes: &AxisSpace) -> Result<Vec<MotionBlock>, Box<dyn std::error::Error>> {
        self.points
            .windows(2)
            .enumerate()
            .map(|(index, pair)| {
                let start = axes.position(pair[0])?;
                let end = axes.position(pair[1])?;
                let path = LinearPath::new(start, end)?;
                let feed = match index % 5 {
                    0 => 45.0,
                    1 | 2 => 70.0,
                    _ => 55.0,
                };
                let mut block = MotionBlock::new(path, FeedRate::millimeters_per_second(feed)?);
                if self.blend {
                    block = block.with_path_control(PathControl::Blend {
                        tolerance: PathTolerance::new(self.blend_tolerance)?,
                    });
                }
                if self.mixed_permissions && index % 19 == 7 {
                    block = block.protect_after();
                }
                if self.mixed_permissions && index % 23 == 11 {
                    block = block.stop_after();
                }
                if self.mixed_permissions && index % 29 == 9 {
                    block = block.with_path_control(PathControl::ExactPath);
                }
                if self.mixed_permissions && index % 17 == 5 {
                    block = block.with_path_control(PathControl::ExactStop);
                }
                Ok(block)
            })
            .collect()
    }
}
