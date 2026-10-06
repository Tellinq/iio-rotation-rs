use std::fs;
use std::io;
use std::path::PathBuf;
use std::thread;
use std::time::Duration;

// Thresholds from the original script
const THRESHOLD_LANDSCAPE: f64 = 35.0;
const THRESHOLD_PORTRAIT: f64 = 35.0;
const THRESHOLD_FACE_DOWN: f64 = 70.0;
const THRESHOLD_TILT: f64 = 20.0;
const TILT_MAX: f64 = 90.0;
const SAME_AXIS_LIMIT: f64 = 5.0;
const R2D: f64 = 180.0 / std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Orientation {
    Undefined,
    Normal,
    BottomUp,
    LeftUp,
    RightUp,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Tilt {
    Undefined,
    Vertical,
    TiltedUp,
    TiltedDown,
    FaceUp,
    FaceDown,
}

#[derive(Debug)]
pub struct AccelSensor {
    pub path: PathBuf,
}

impl AccelSensor {
    /// Detect all accel_3d sensors by scanning /sys/bus/iio/devices.
    pub fn detect() -> Vec<AccelSensor> {
        let mut sensors = Vec::new();

        if let Ok(entries) = fs::read_dir("/sys/bus/iio/devices/") {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.is_dir() {
                    let name_path = path.join("name");
                    if let Ok(name) = fs::read_to_string(&name_path) {
                        if name.trim() == "accel_3d" {
                            sensors.push(AccelSensor { path });
                        }
                    }
                }
            }
        }

        // Sort by the numeric part of "iio:deviceX"
        sensors.sort_by_key(|s| {
            s.path
                .file_name()
                .and_then(|n| n.to_str())
                .and_then(|n| n.strip_prefix("iio:device"))
                .and_then(|n| n.parse::<u32>().ok())
                .unwrap_or(u32::MAX)
        });

        sensors
    }


    /// Read raw x, y, z values.
    pub fn read_raw(&self) -> Result<(f64, f64, f64), io::Error> {
        let x_path = self.path.join("in_accel_x_raw");
        let y_path = self.path.join("in_accel_y_raw");
        let z_path = self.path.join("in_accel_z_raw");
        let x = fs::read_to_string(x_path)?.trim().parse().map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "Invalid x value"))?;
        let y = fs::read_to_string(y_path)?.trim().parse().map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "Invalid y value"))?;
        let z = fs::read_to_string(z_path)?.trim().parse().map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "Invalid z value"))?;
        Ok((x, y, z))
    }

    /// Read scale (default to 1.0 if not present).
    pub fn read_scale(&self) -> f64 {
        let scale_path = self.path.join("in_accel_scale");
        fs::read_to_string(scale_path)
            .ok()
            .and_then(|s| s.trim().parse().ok())
            .unwrap_or(1.0)
    }

    /// Compute orientation and tilt based on previous values (ports the script's logic).
    pub fn compute(&self, prev_orientation: Orientation, _prev_tilt: Tilt) -> Result<(Orientation, Tilt), io::Error> {
        let (ax, ay, az) = self.read_raw()?;
        let scale = self.read_scale();

        // Convert to internal units
        let x = ax * scale * 256.0 / 9.81;
        let y = ay * scale * 256.0 / 9.81;
        let z = az * scale * 256.0 / 9.81;

        // Tilt calculation
        let t = (z.atan2((x.powi(2) + y.powi(2)).sqrt()) * R2D).round();
        let art = t.abs();
        let tilt = if art <= THRESHOLD_TILT {
            Tilt::Vertical
        } else if art < THRESHOLD_FACE_DOWN {
            if t > 0.0 { Tilt::TiltedUp } else { Tilt::TiltedDown }
        } else if art <= TILT_MAX {
            if t > 0.0 { Tilt::FaceUp } else { Tilt::FaceDown }
        } else {
            Tilt::Undefined
        };

        // Orientation calculation
        let portrait = (x.atan2((y.powi(2) + z.powi(2)).sqrt()) * R2D).round();
        let landscape = (y.atan2((x.powi(2) + z.powi(2)).sqrt()) * R2D).round();
        let ap = portrait.abs();
        let al = landscape.abs();

        let orientation = if ap > THRESHOLD_PORTRAIT && al > THRESHOLD_LANDSCAPE {
            prev_orientation
        } else if ap > THRESHOLD_PORTRAIT {
            let o = if portrait > 0.0 { Orientation::LeftUp } else { Orientation::RightUp };
            if (prev_orientation == Orientation::LeftUp || prev_orientation == Orientation::RightUp) && ap < SAME_AXIS_LIMIT {
                prev_orientation
            } else {
                o
            }
        } else if al > THRESHOLD_LANDSCAPE {
            let o = if landscape > 0.0 { Orientation::BottomUp } else { Orientation::Normal };
            if (prev_orientation == Orientation::Normal || prev_orientation == Orientation::BottomUp) && al < SAME_AXIS_LIMIT {
                prev_orientation
            } else {
                o
            }
        } else {
            prev_orientation
        };

        Ok((orientation, tilt))
    }
}

/// Polling function: Calls callback with (orientation, tilt) every interval_ms.
pub fn poll_sensor(sensor: &AccelSensor, interval_ms: u64, mut prev_o: Orientation, mut prev_t: Tilt, callback: impl Fn(Orientation, Tilt)) {
    loop {
        if let Ok((o, t)) = sensor.compute(prev_o, prev_t) {
            callback(o, t);
            prev_o = o;
            prev_t = t;
        }
        thread::sleep(Duration::from_millis(interval_ms));
    }
}