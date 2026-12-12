//! Single-zone range input and robot-wide walking assistance.

use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};

use arc_swap::{ArcSwap, ArcSwapOption};
use duck_ipc_proto as proto;
use serde::Deserialize;
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::task::JoinHandle;

const MIN_DISTANCE_MM: u32 = 20;
const MAX_DISTANCE_MM: u32 = 2500;
const MAX_OFFSET_MM: i32 = (MAX_DISTANCE_MM - MIN_DISTANCE_MM) as i32;
/// Keep ranging this long after the last walking step, so short stops don't toggle it.
const RANGING_TAIL_NS: u64 = 5_000_000_000;
const READING_MAX_AGE_NS: u64 = 800_000_000;

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct Reading {
    distance_mm: Option<u32>,
    sensor_status: proto::DistanceSensorStatus,
    sampled_monotonic_ns: u64,
    #[serde(rename = "raw_distance_mm")]
    _raw_distance_mm: Option<serde::de::IgnoredAny>,
}

#[derive(Debug, Clone, Copy)]
pub struct SensorConfig {
    pub hz: u32,
    pub timing_budget_ms: Option<u32>,
    pub signal_rate_limit: Option<f64>,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self { hz: 20, timing_budget_ms: None, signal_rate_limit: None }
    }
}

pub struct Shared {
    sensor_enabled: bool,
    setting: ArcSwap<proto::ObstacleParams>,
    reading: ArcSwapOption<Reading>,
    active: AtomicBool,
    offset_mm: AtomicI32,
    calibration_path: Mutex<Option<PathBuf>>,
    /// Last time something needed ranging (walking with assistance, calibration).
    range_wanted_ns: AtomicU64,
}

impl Default for Shared {
    fn default() -> Self {
        Self {
            sensor_enabled: true,
            setting: ArcSwap::from_pointee(proto::ObstacleParams::default()),
            reading: ArcSwapOption::empty(),
            active: AtomicBool::new(false),
            offset_mm: AtomicI32::new(0),
            calibration_path: Mutex::new(None),
            range_wanted_ns: AtomicU64::new(0),
        }
    }
}

impl Shared {
    pub fn new(sensor_enabled: bool, params_path: &Path) -> Self {
        let path = params_path.with_extension("tof-offset-mm");
        let offset_mm = fs::read_to_string(&path)
            .and_then(|text| text.trim().parse::<i32>().ok()
                .filter(|offset| (-MAX_OFFSET_MM..=MAX_OFFSET_MM).contains(offset))
                .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "invalid ToF offset")));
        let offset_mm = match offset_mm {
            Ok(offset) => offset,
            Err(error) => {
                if error.kind() != io::ErrorKind::NotFound {
                    tracing::warn!(%error, path = %path.display(), "could not load ToF calibration");
                }
                0
            }
        };
        Self {
            sensor_enabled,
            offset_mm: AtomicI32::new(offset_mm),
            calibration_path: Mutex::new(Some(path)),
            ..Self::default()
        }
    }

    /// Ranging buzzes audibly, so the sensor runs only while walking needs it, plus a tail.
    pub fn ranging_wanted(&self, now_ns: u64) -> bool {
        now_ns.saturating_sub(self.range_wanted_ns.load(Ordering::Relaxed)) < RANGING_TAIL_NS
    }

    pub fn want_ranging(&self, now_ns: u64) {
        self.range_wanted_ns.store(now_ns, Ordering::Relaxed);
    }

    pub fn sensor_enabled(&self) -> bool {
        self.sensor_enabled
    }

    pub fn set(&self, params: proto::ObstacleParams, _now_ns: u64) -> Result<(), &'static str> {
        if params.enabled && !self.sensor_enabled {
            return Err("the ToF sensor is disabled");
        }
        if !(proto::OBSTACLE_MIN_THRESHOLD_MM..=proto::OBSTACLE_MAX_THRESHOLD_MM)
            .contains(&params.threshold_mm)
        {
            return Err("obstacle threshold must be between 100 and 2000 mm");
        }
        if params.clear_delay_ms > proto::OBSTACLE_MAX_CLEAR_DELAY_MS {
            return Err("obstacle clear delay must be between 0 and 5000 ms");
        }
        self.setting.store(Arc::new(params));
        if !params.enabled {
            self.active.store(false, Ordering::Relaxed);
        }
        Ok(())
    }

    fn params(&self) -> proto::ObstacleParams {
        **self.setting.load()
    }

    /// Keep fresh invalid frames distinct from absent/stale frames for scan timing.
    pub fn frame(&self, now_ns: u64) -> Option<(Option<u32>, u64)> {
        let reading = self.reading.load();
        self.corrected_frame(reading.as_deref()?, now_ns)
    }

    fn corrected_frame(&self, reading: &Reading, now_ns: u64) -> Option<(Option<u32>, u64)> {
        let (distance, stamp) = Self::reading_frame(reading, now_ns)?;
        let offset = self.offset_mm.load(Ordering::Relaxed);
        Some((distance.map(|mm| (mm as i32 + offset)
            .clamp(MIN_DISTANCE_MM as i32, MAX_DISTANCE_MM as i32) as u32), stamp))
    }

    pub fn calibrate(&self, reference_mm: u32) -> Result<(), &'static str> {
        if !(MIN_DISTANCE_MM..=MAX_DISTANCE_MM).contains(&reference_mm) {
            return Err("实际距离须在 2 至 250 cm 之间");
        }
        // A paused sensor has no fresh reading: wake it, so a retry a second later succeeds.
        self.want_ranging(proto::clock::monotonic_ns());
        let reading = self.reading.load();
        let distance = reading.as_deref().filter(|_| self.sensor_enabled)
            .and_then(|reading| Self::reading_frame(reading, proto::clock::monotonic_ns()))
            .and_then(|(distance, _)| distance)
            .ok_or("当前没有有效的 ToF 距离，请放好物体后重试")?;
        let offset = reference_mm as i32 - distance as i32;
        self.set_offset(offset)
    }

    pub fn offset(&self) -> i32 {
        self.offset_mm.load(Ordering::Relaxed)
    }

    pub fn set_offset(&self, offset: i32) -> Result<(), &'static str> {
        if !(-MAX_OFFSET_MM..=MAX_OFFSET_MM).contains(&offset) {
            return Err("ToF 校准偏差超出允许范围");
        }
        let path = self.calibration_path.lock().map_err(|_| "无法保存 ToF 校准")?;
        let Some(path) = path.as_deref() else {
            return Err("无法保存 ToF 校准");
        };
        let pending = path.with_extension("tof-offset-mm.tmp");
        let write = || -> io::Result<()> {
            let mut file = fs::File::create(&pending)?;
            writeln!(file, "{offset}")?;
            file.sync_all()?;
            fs::rename(&pending, path)
        };
        if let Err(error) = write() {
            tracing::warn!(%error, path = %path.display(), "could not save ToF calibration");
            let _ = fs::remove_file(&pending);
            return Err("无法保存 ToF 校准");
        }
        self.offset_mm.store(offset, Ordering::Relaxed);
        Ok(())
    }

    fn reading_frame(reading: &Reading, now_ns: u64) -> Option<(Option<u32>, u64)> {
        if reading.sampled_monotonic_ns == 0
            || now_ns < reading.sampled_monotonic_ns
            || now_ns - reading.sampled_monotonic_ns > READING_MAX_AGE_NS
        {
            return None;
        }
        Some((reading.distance_mm.filter(|distance| {
            reading.sensor_status == proto::DistanceSensorStatus::Valid
                && (MIN_DISTANCE_MM..=MAX_DISTANCE_MM).contains(distance)
        }),
            reading.sampled_monotonic_ns))
    }

    fn distance(&self, now_ns: u64) -> Option<u32> {
        self.frame(now_ns).and_then(|(distance, _)| distance)
    }

    fn sensor_status(reading: Option<&Reading>, now_ns: u64) -> proto::DistanceSensorStatus {
        use proto::DistanceSensorStatus as Status;
        let Some(reading) = reading else {
            return Status::Unknown;
        };
        if reading.sampled_monotonic_ns == 0 || now_ns < reading.sampled_monotonic_ns {
            return Status::Unknown;
        }
        if matches!(reading.sensor_status, Status::Unavailable | Status::Error) {
            return reading.sensor_status;
        }
        if now_ns - reading.sampled_monotonic_ns > READING_MAX_AGE_NS {
            return Status::Unknown;
        }
        if reading.sensor_status == Status::Valid
            && !reading.distance_mm.is_some_and(|distance| {
                (MIN_DISTANCE_MM..=MAX_DISTANCE_MM).contains(&distance)
            })
        {
            return Status::Invalid;
        }
        reading.sensor_status
    }

    pub fn status(&self, now_ns: u64) -> proto::ObstacleStatus {
        let params = self.params();
        let reading = self.reading.load();
        let reading = reading.as_deref();
        proto::ObstacleStatus {
            distance_mm: reading
                .and_then(|reading| self.corrected_frame(reading, now_ns))
                .and_then(|(distance, _)| distance),
            sensor_status: if self.sensor_enabled {
                Self::sensor_status(reading, now_ns)
            } else {
                proto::DistanceSensorStatus::Unavailable
            },
            enabled: params.enabled,
            threshold_mm: params.threshold_mm,
            clear_delay_ms: params.clear_delay_ms,
            active: params.enabled && self.active.load(Ordering::Relaxed),
        }
    }
}

#[derive(Default)]
pub struct Assistance {
    active: bool,
    clear_since_ns: Option<u64>,
}

impl Assistance {
    /// Apply only the additional yaw; manual smoothing remains independent.
    pub fn apply(
        &mut self,
        shared: &Shared,
        now_ns: u64,
        eligible: bool,
        requested: [f64; 3],
        mut smoothed: [f64; 3],
        max_angular: Option<f64>,
    ) -> [f64; 3] {
        let params = shared.params();
        if params.enabled && eligible && requested.iter().any(|value| *value != 0.0) {
            shared.want_ranging(now_ns);
        }
        if !params.enabled || !eligible || requested.iter().all(|value| *value == 0.0) {
            self.active = false;
            self.clear_since_ns = None;
        } else {
            let distance = shared.distance(now_ns).unwrap_or(MAX_DISTANCE_MM);
            if distance < params.threshold_mm {
                self.active = true;
                self.clear_since_ns = None;
            } else if distance > params.threshold_mm && self.active {
                let since = *self.clear_since_ns.get_or_insert(now_ns);
                if now_ns.saturating_sub(since) >= u64::from(params.clear_delay_ms) * 1_000_000 {
                    self.active = false;
                    self.clear_since_ns = None;
                }
            } else {
                self.clear_since_ns = None;
            }
        }
        if self.active {
            smoothed[2] += if requested[2] > 0.0 { 1.0 } else { -1.0 };
            if let Some(limit) = max_angular {
                smoothed[2] = smoothed[2].clamp(-limit, limit);
            }
        }
        shared.active.store(self.active, Ordering::Relaxed);
        smoothed
    }
}

/// The optional adjacent launcher exists only where this sensor is installed.
/// `wanted` gates ranging: the VL53L0X laser ranging is audible in the head (a buzz at
/// the polling rate), so the sensor is paused unless walking with assistance needs it.
pub fn start_sensor(
    real_hardware: bool, shared: Arc<Shared>, config: SensorConfig,
    wanted: impl Fn() -> bool + Send + 'static,
) -> Option<JoinHandle<()>> {
    if !real_hardware {
        return None;
    }
    Some(tokio::spawn(async move {
        if let Err(error) = run_sensor(Arc::clone(&shared), config, wanted).await {
            tracing::warn!(%error, "single-zone distance sensor unavailable");
        }
        shared.reading.store(None);
    }))
}

async fn run_sensor(shared: Arc<Shared>, config: SensorConfig, wanted: impl Fn() -> bool) -> io::Result<()> {
    let executable = std::env::current_exe()?;
    let launcher = executable
        .parent()
        .ok_or_else(|| io::Error::other("no executable directory"))?
        .join("tof-distance-service");
    run_sensor_at(shared, &launcher, config, wanted).await
}

async fn run_sensor_at(
    shared: Arc<Shared>, launcher: &Path, config: SensorConfig, wanted: impl Fn() -> bool,
) -> io::Result<()> {
    if !launcher.exists() {
        tracing::info!(path = %launcher.display(), "single-zone sensor launcher not installed");
        return Ok(());
    }
    let mut command = tokio::process::Command::new(&launcher);
    command
        .args(["--bus", "5", "--hz"])
        .arg(config.hz.to_string())
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    if let Some(ms) = config.timing_budget_ms { command.arg("--timing-budget-ms").arg(ms.to_string()); }
    if let Some(rate) = config.signal_rate_limit { command.arg("--signal-rate-limit").arg(rate.to_string()); }
    tracing::info!(?config, "single-zone distance sensor configured");
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::process::CommandExt;
        let parent = unsafe { libc::getpid() };
        command.as_std_mut().process_group(0);
        // SAFETY: the child only invokes libc and constructs errno errors after fork.
        unsafe {
            command.as_std_mut().pre_exec(move || {
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                    return Err(io::Error::last_os_error());
                }
                if libc::getppid() != parent {
                    return Err(io::Error::from_raw_os_error(libc::ESRCH));
                }
                Ok(())
            });
        }
    }
    let mut child = command.spawn()?;
    let stdout = child
        .stdout
        .take()
        .ok_or_else(|| io::Error::other("missing sensor output"))?;
    let stderr = child.stderr.take().ok_or_else(|| io::Error::other("missing sensor diagnostics"))?;
    let diagnostics = tokio::spawn(async move {
        let mut lines = BufReader::new(stderr).lines();
        loop {
            match lines.next_line().await {
                Ok(Some(line)) => tracing::warn!("single-zone sensor diagnostic: {line}"),
                Ok(None) => break,
                Err(error) => {
                    tracing::warn!(%error, "single-zone sensor diagnostic stream failed");
                    break;
                }
            }
        }
    });
    let mut lines = BufReader::new(stdout).lines();
    let pid = child.id();
    let mut paused = false;
    let mut check = tokio::time::interval(std::time::Duration::from_millis(100));
    loop {
        tokio::select! {
            line = lines.next_line() => {
                let Some(line) = line? else { break };
                if paused { continue; }
                match serde_json::from_str::<Reading>(&line) {
                    Ok(reading) => shared.reading.store(Some(Arc::new(reading))),
                    Err(error) => {
                        shared.reading.store(None);
                        return Err(io::Error::other(format!("invalid sensor frame: {error}")));
                    }
                }
            }
            _ = check.tick() => {
                let pause = !wanted();
                if pause != paused && let Some(_pid) = pid {
                    // SIGSTOP between single-shot ranges stops the laser; SIGCONT resumes.
                    #[cfg(target_os = "linux")]
                    unsafe { libc::kill(_pid as i32, if pause { libc::SIGSTOP } else { libc::SIGCONT }); }
                    if pause { shared.reading.store(None); }
                    tracing::info!(paused = pause, "single-zone distance sensor");
                    paused = pause;
                }
            }
        }
    }
    let status = child.wait().await?;
    if let Err(error) = diagnostics.await {
        tracing::warn!(%error, "single-zone sensor diagnostic task failed");
    }
    Err(io::Error::other(format!("sensor process exited: {status}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proto::DistanceSensorStatus;

    #[test]
    fn calibration_uses_fresh_unadjusted_distance_and_is_restored_from_disk() {
        let now = proto::clock::monotonic_ns();
        let config = std::env::temp_dir().join(format!("robotd-tof-{}-{now}.toml", std::process::id()));
        let shared = Shared::new(true, &config);
        let set_reading = |status, stamp| {
            shared.reading.store(Some(Arc::new(Reading {
                distance_mm: Some(183),
                sensor_status: status,
                sampled_monotonic_ns: stamp,
                _raw_distance_mm: None,
            })));
        };
        assert!(shared.calibrate(200).is_err());
        set_reading(DistanceSensorStatus::Valid, now);
        shared.calibrate(200).unwrap();
        assert_eq!(shared.status(now).distance_mm, Some(200));
        set_reading(DistanceSensorStatus::Valid, proto::clock::monotonic_ns());
        shared.calibrate(210).unwrap();
        assert_eq!(shared.distance(proto::clock::monotonic_ns()), Some(210));
        set_reading(DistanceSensorStatus::Invalid, proto::clock::monotonic_ns());
        assert!(shared.calibrate(200).is_err());
        assert_eq!(shared.distance(proto::clock::monotonic_ns()), None);
        set_reading(DistanceSensorStatus::Valid, 1);
        assert!(shared.calibrate(200).is_err());
        let restarted = Shared::new(true, &config);
        assert_eq!(restarted.offset_mm.load(Ordering::Relaxed), 27);
        restarted.set_offset(-42).unwrap();
        assert_eq!(restarted.offset(), -42);
        assert!(restarted.set_offset(MAX_OFFSET_MM + 1).is_err());
        assert_eq!(Shared::new(true, &config).offset(), -42);
        fs::remove_file(config.with_extension("tof-offset-mm")).unwrap();
    }
}

#[cfg(test)]
mod ranging_tests {
    use super::*;

    #[test]
    fn ranging_runs_only_while_walking_and_for_a_tail() {
        let shared = Shared::default();
        shared.set(proto::ObstacleParams { enabled: true, ..Default::default() }, 0).unwrap();
        let now = 10 * RANGING_TAIL_NS;
        assert!(!shared.ranging_wanted(now));
        let mut assistance = Assistance::default();
        assistance.apply(&shared, now, true, [0.0; 3], [0.0; 3], None);
        assert!(!shared.ranging_wanted(now), "standing still keeps it paused");
        assistance.apply(&shared, now, false, [0.2, 0.0, 0.0], [0.0; 3], None);
        assert!(!shared.ranging_wanted(now), "ineligible walking keeps it paused");
        assistance.apply(&shared, now, true, [0.2, 0.0, 0.0], [0.0; 3], None);
        assert!(shared.ranging_wanted(now + RANGING_TAIL_NS - 1));
        assert!(!shared.ranging_wanted(now + RANGING_TAIL_NS));
    }
}
