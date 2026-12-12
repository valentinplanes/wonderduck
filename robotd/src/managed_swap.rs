//! Advance an online policy replacement without waiting for filesystem or model work in the servo loop.

use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use sha2::{Digest, Sha256};

use crate::managed_models::{self, CommitError, Request, StagedConfig};
use crate::{
    Bringup, Controller, Driving, Intents, NUM_JOINTS, PolicyNames, RobotState, Slot,
    SlotErrors, params, proto, publish_managed_models, slot_report, transfer_precision,
    try_controller_with_candidate,
};

struct Prepared<T> {
    replacement: T,
    staged: StagedConfig,
}

type CommitResult = Receiver<Result<(), CommitError>>;

enum Phase<T> {
    Preparing(Receiver<Result<Option<Prepared<T>>, String>>),
    Committing {
        replacement: T,
        result: CommitResult,
    },
    Committed {
        replacement: T,
        handoff: Handoff,
    },
}

#[derive(Debug, PartialEq)]
enum Outcome {
    Unchanged,
    Failed(String),
    Uncertain(String),
}

impl Outcome {
    fn publish(self, shared: &managed_models::Shared, operation: &managed_models::Operation) {
        let (status, error) = match self {
            Self::Unchanged => ("unchanged", None),
            Self::Failed(reason) => ("failed", Some(reason)),
            Self::Uncertain(reason) => ("uncertain", Some(reason)),
        };
        shared.finish(operation, status, error);
    }
}

impl<T> Phase<T> {
    /// A worker may already have finished when it is first polled. Advance through every
    /// result currently available, including a commit completed in the preparation tick.
    fn poll(
        self,
        start_commit: impl FnOnce(&T, StagedConfig) -> Result<CommitResult, String>,
    ) -> Result<Self, Outcome> {
        let phase = match self {
            Self::Preparing(result) => match result.try_recv() {
                Ok(Ok(Some(prepared))) => {
                    let result = start_commit(&prepared.replacement, prepared.staged)
                        .map_err(Outcome::Failed)?;
                    Self::Committing {
                        replacement: prepared.replacement,
                        result,
                    }
                }
                Ok(Ok(None)) => return Err(Outcome::Unchanged),
                Ok(Err(reason)) => return Err(Outcome::Failed(reason)),
                Err(TryRecvError::Disconnected) => {
                    return Err(Outcome::Failed("模型准备线程异常退出".into()));
                }
                Err(TryRecvError::Empty) => return Ok(Self::Preparing(result)),
            },
            other => other,
        };
        match phase {
            Self::Committing {
                replacement,
                result,
            } => match result.try_recv() {
                Ok(Ok(())) => Ok(Self::Committed {
                    replacement,
                    handoff: Handoff::default(),
                }),
                Ok(Err(CommitError::NotApplied(reason))) => Err(Outcome::Failed(reason)),
                Ok(Err(CommitError::Uncertain(reason))) => Err(Outcome::Uncertain(reason)),
                Err(TryRecvError::Disconnected) => Err(Outcome::Uncertain(
                    "模型配置提交结果未知；请检查当前模型配置".into(),
                )),
                Err(TryRecvError::Empty) => Ok(Self::Committing {
                    replacement,
                    result,
                }),
            },
            other => Ok(other),
        }
    }

    fn stopped(&self) -> Outcome {
        let reason = "控制服务已停止".into();
        match self {
            Self::Preparing(_) => Outcome::Failed(reason),
            Self::Committing { .. } | Self::Committed { .. } => Outcome::Uncertain(reason),
        }
    }
}

#[derive(Default)]
struct Handoff {
    disturbs: bool,
    home_started: bool,
}

impl Handoff {
    fn ready(
        &mut self,
        active: bool,
        disturbs: bool,
        enabled: bool,
        bringup: &mut Bringup,
        fresh_position: impl FnOnce() -> Option<[f64; NUM_JOINTS]>,
        now: Instant,
    ) -> bool {
        self.disturbs |= disturbs;
        if active && self.disturbs && *bringup == Bringup::Ready && !self.home_started {
            if let Some(from) = fresh_position() {
                *bringup = Bringup::Homing { from, since: now };
                self.home_started = true;
            }
            return false;
        }
        !enabled || !matches!(bringup, Bringup::Homing { .. })
    }
}

pub(super) struct ManagedSwap {
    request: Arc<Request>,
    candidate: params::PolicyParams,
    config: params::ResolvedPolicy,
    phase: Phase<Box<Controller>>,
}

pub(super) struct Tick<'a> {
    pub state: &'a RobotState,
    pub intents: &'a Intents,
    pub controller: &'a mut Option<Controller>,
    pub policy_params: &'a mut params::PolicyParams,
    pub policy_cfg: &'a mut params::ResolvedPolicy,
    pub slot_errors: &'a SlotErrors,
    pub motion_active: bool,
    pub stopping_or_feedback_lost: bool,
    pub bringup: &'a mut Bringup,
    pub hold: &'a mut [f64; NUM_JOINTS],
    pub last_targets: &'a [f64; NUM_JOINTS],
    pub last_sample: Option<&'a duck_control::Sensors>,
    pub sensors_read_ns: u64,
    pub period: Duration,
    pub now: Instant,
}

impl Tick<'_> {
    fn interrupted(&self) -> bool {
        self.stopping_or_feedback_lost
            || self.state.stopping.load(Ordering::Acquire)
            || self.state.exit_sit.load(Ordering::Acquire) != 0
    }

    fn start_commit(
        &self,
        request: &Request,
        replacement: &Controller,
        staged: StagedConfig,
    ) -> Result<CommitResult, String> {
        let shared = &self.state.managed_models;
        if !shared.matches_current(&request.model, &request.expected_sha256) {
            return Err("模型已变化，请刷新后重试".into());
        }
        if proto::is_custom_model_id(&request.model)
            && params::is_none_sentinel(&request.path)
            && self.intents.enabled()
        {
            return Err("停用策略后才能删除自定义模型".into());
        }
        if self.interrupted() {
            return Err("机器人正在关闭或设备采样中断".into());
        }
        if let Some(current) = self.controller.as_ref() {
            replacement
                .check_precision_transfer_from(current)
                .map_err(|error| error.to_string())?;
        }
        let candidate = request.path.clone();
        let expected_digest = request.candidate_sha256.clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("model-commit".into())
            .spawn(move || {
                let _ = tx.send(staged.commit_checked(&candidate, &expected_digest));
            })
            .map_err(|error| error.to_string())?;
        Ok(rx)
    }
}

impl ManagedSwap {
    pub(super) fn start(
        request: Arc<Request>,
        current: &params::PolicyParams,
        state: &RobotState,
        params_path: &Path,
        limp_fall: bool,
        home: [f64; NUM_JOINTS],
    ) -> Result<Self, String> {
        let candidate = managed_candidate(current, &request.model, &request.path)?;
        if !state
            .managed_models
            .matches_current(&request.model, &request.expected_sha256)
        {
            return Err("模型已变化，请刷新后重试".into());
        }
        let config = candidate.resolved();
        let load_config = config.clone();
        let worker_request = Arc::clone(&request);
        let params_path = params_path.to_owned();
        let tick = Duration::from_micros(state.period_us);
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("model-prepare".into())
            .spawn(move || {
                let _ = tx.send(prepare(
                    &worker_request,
                    &load_config,
                    &params_path,
                    limp_fall,
                    home,
                    tick,
                ));
            })
            .map_err(|error| error.to_string())?;
        Ok(Self {
            request,
            candidate,
            config,
            phase: Phase::Preparing(rx),
        })
    }

    pub(super) fn poll(mut self, tick: Tick<'_>) -> Option<Self> {
        let shared = &tick.state.managed_models;
        let phase = match self
            .phase
            .poll(|replacement, staged| tick.start_commit(&self.request, replacement, staged))
        {
            Ok(phase) => phase,
            Err(outcome) => {
                outcome.publish(shared, &self.request.operation);
                return None;
            }
        };
        let Phase::Committed {
            replacement,
            mut handoff,
        } = phase
        else {
            self.phase = phase;
            return Some(self);
        };
        if tick.interrupted() {
            if handoff.home_started && matches!(tick.bringup, Bringup::Homing { .. }) {
                *tick.hold = *tick.last_targets;
                *tick.bringup = Bringup::Ready;
            }
            Outcome::Uncertain("服务正在关闭或设备采样中断，模型已写入配置但尚未确认切换".into())
                .publish(shared, &self.request.operation);
            return None;
        }
        let driving = if tick.motion_active {
            tick.controller.as_ref().and_then(Controller::driving)
        } else {
            None
        };
        let disturbs = managed_disturbs(&self.request.model, driving.as_ref());
        let fresh_position = || {
            let age = proto::clock::monotonic_ns().saturating_sub(tick.sensors_read_ns);
            if tick.sensors_read_ns == 0 || age > (tick.period * 2).as_nanos() as u64 {
                return None;
            }
            tick.last_sample.map(|sample| sample.positions)
        };
        if !handoff.ready(
            tick.motion_active,
            disturbs,
            tick.intents.enabled(),
            tick.bringup,
            fresh_position,
            tick.now,
        ) {
            self.phase = Phase::Committed {
                replacement,
                handoff,
            };
            return Some(self);
        }
        let mut replacement = Some(*replacement);
        if let Err(error) = transfer_precision(tick.state, tick.controller, &mut replacement) {
            Outcome::Uncertain(error.to_string()).publish(shared, &self.request.operation);
            return None;
        }
        if !handoff.disturbs
            && let (Some(new), Some(old)) = (replacement.as_mut(), tick.controller.as_ref())
        {
            new.carry_over(old);
        }
        *tick.controller = replacement;
        *tick.policy_params = self.candidate;
        *tick.policy_cfg = self.config;
        tick.state
            .policies
            .store(Arc::new(PolicyNames::of(tick.policy_cfg)));
        tick.state.policy_slots.store(Arc::new(slot_report(
            tick.policy_params,
            tick.policy_cfg,
            tick.slot_errors,
        )));
        publish_managed_models(tick.state, tick.intents, tick.controller, tick.policy_cfg);
        shared.finish(&self.request.operation, "applied", None);
        None
    }

    pub(super) fn stop(self, shared: &managed_models::Shared) {
        self.phase
            .stopped()
            .publish(shared, &self.request.operation);
    }
}

fn prepare(
    request: &Request,
    config: &params::ResolvedPolicy,
    params_path: &Path,
    limp_fall: bool,
    home: [f64; NUM_JOINTS],
    tick: Duration,
) -> Result<Option<Prepared<Box<Controller>>>, String> {
    let path = &request.path;
    let bytes = if params::is_none_sentinel(path) {
        None
    } else {
        Some(std::fs::read(path).map_err(|error| format!("{}: {error}", path.display()))?)
    };
    let digest = bytes.as_ref().map_or_else(String::new, |bytes| {
        Sha256::digest(bytes)
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect()
    });
    if digest != request.candidate_sha256 {
        return Err("模型文件摘要与上传内容不一致".into());
    }
    if digest == request.expected_sha256 {
        return Ok(None);
    }
    let replacement = try_controller_with_candidate(
        config,
        limp_fall,
        Some(home),
        bytes.as_deref().map(|bytes| (path.as_path(), bytes)),
        tick,
    )
    .map_err(|error| error.to_string())?
    .ok_or("策略未启用")?;
    let staged = managed_models::stage(
        params_path,
        &request.operation.id,
        &request.model,
        path,
        &digest,
    )?;
    Ok(Some(Prepared {
        replacement: Box::new(replacement),
        staged,
    }))
}

fn managed_candidate(
    current: &params::PolicyParams,
    model: &str,
    path: &Path,
) -> Result<params::PolicyParams, String> {
    let mut candidate = current.clone();
    if proto::is_custom_model_id(model) && params::is_none_sentinel(path) {
        candidate.skills.retain(|skill| skill.name != model);
    } else if let Some(slot) = Slot::parse(model) {
        let cfg = current.resolved();
        if slot == Slot::Velstand && cfg.velstand_available {
            let path = (!params::is_none_sentinel(path)).then(|| path.to_owned());
            candidate.set_slot(slot, path);
        } else if cfg.slot(slot).is_some() {
            candidate.set_slot(slot, Some(path.to_owned()));
        } else {
            return Err(format!("{model} is not enabled"));
        }
    } else if let Some(skill) = candidate
        .skills
        .iter_mut()
        .find(|skill| skill.name == model)
    {
        skill.path = Some(path.to_owned());
    } else if let Some(mut skill) = candidate
        .resolved_skills()
        .into_iter()
        .find(|skill| skill.name == model)
    {
        skill.path = Some(path.to_owned());
        candidate.skills.push(skill);
    } else if proto::is_custom_model_id(model) {
        candidate
            .skills
            .push(managed_models::custom_skill(model, path));
    } else {
        return Err(format!("{model} is not enabled"));
    }
    Ok(candidate)
}

fn managed_disturbs(model: &str, driving: Option<&Driving>) -> bool {
    match driving {
        Some(Driving::Walk) => matches!(model, "walk" | "velstand"),
        Some(Driving::Stand) => matches!(model, "stand" | "velstand"),
        Some(Driving::Velstand) => model == "velstand",
        Some(Driving::SitStand) => model == "sitstand",
        Some(Driving::Seated) | None => false,
        Some(Driving::GroundPick) => model == "ground_pick",
        Some(Driving::Skill(name)) => model == name,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reply<T>(value: T) -> Receiver<T> {
        let (tx, rx) = mpsc::sync_channel(1);
        tx.send(value).unwrap();
        rx
    }

    fn no_commit(_: &u8, _: StagedConfig) -> Result<CommitResult, String> {
        panic!("unexpected commit");
    }

    #[test]
    fn polls_a_ready_commit_in_the_preparation_tick() {
        let (tx, loading) = mpsc::sync_channel(1);
        let waiting = Phase::Preparing(loading).poll(no_commit).unwrap();
        assert!(matches!(waiting, Phase::Preparing(_)));
        tx.send(Ok(Some(Prepared {
            replacement: 42,
            staged: managed_models::stage(
                &std::env::temp_dir().join(format!("swap-poll-{}.toml", std::process::id())),
                "prepare",
                "walk",
                Path::new("test.onnx"),
                "test",
            )
            .unwrap(),
        })))
        .unwrap();
        let next = waiting
            .poll(|replacement, _staged| {
                assert_eq!(*replacement, 42);
                Ok(reply(Ok(())))
            })
            .unwrap();
        assert!(matches!(
            next,
            Phase::Committed {
                replacement: 42,
                ..
            }
        ));
        assert!(matches!(next.stopped(), Outcome::Uncertain(_)));
    }

    #[test]
    fn unchanged_and_disconnected_preparation_never_start_a_commit() {
        let unchanged = Phase::Preparing(reply(Ok(None))).poll(no_commit);
        assert!(matches!(unchanged, Err(Outcome::Unchanged)));
        let (tx, rx) = mpsc::sync_channel(1);
        drop(tx);
        let preparing = Phase::Preparing(rx);
        assert!(matches!(preparing.stopped(), Outcome::Failed(_)));
        assert!(matches!(preparing.poll(no_commit), Err(Outcome::Failed(_))));
    }

    #[test]
    fn distinguishes_unapplied_commits_from_unknown_durable_state() {
        let (tx, result) = mpsc::sync_channel(1);
        let committing = Phase::Committing {
            replacement: 3,
            result,
        }
        .poll(no_commit)
        .unwrap();
        assert!(matches!(committing, Phase::Committing { .. }));
        assert!(matches!(committing.stopped(), Outcome::Uncertain(_)));
        drop(tx);
        assert!(matches!(
            committing.poll(no_commit),
            Err(Outcome::Uncertain(_))
        ));

        for (error, expected) in [
            (
                CommitError::NotApplied("rename".into()),
                Outcome::Failed("rename".into()),
            ),
            (
                CommitError::Uncertain("fsync".into()),
                Outcome::Uncertain("fsync".into()),
            ),
        ] {
            let phase = Phase::Committing {
                replacement: 3,
                result: reply(Err(error)),
            };
            assert_eq!(phase.poll(no_commit).err(), Some(expected));
        }
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn completed_update_publishes_the_loaded_controller_and_its_durable_identity() {
        let directory =
            std::env::temp_dir().join(format!("robotd-managed-swap-{}", std::process::id()));
        std::fs::create_dir(&directory).unwrap();
        let params_path = directory.join("robotd.toml");
        let fixture = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/feedforward.onnx");
        let mut params = crate::Params::default();
        for slot in Slot::ALL {
            params.policy.set_slot(slot, Some("none".into()));
        }
        params.policy.skills = params
            .policy
            .resolved_skills()
            .into_iter()
            .map(|mut skill| {
                skill.path = Some("none".into());
                skill
            })
            .collect();
        params.policy.walk = Some(fixture.clone());
        let mut cfg = params.policy.resolved();
        let intents = Arc::new(Intents::new());
        let state = RobotState::new(&params, &params_path, intents.clone(), None);
        let id = "custom_0123456789abcdef0123456789abcdef";
        let digest: String = Sha256::digest(std::fs::read(&fixture).unwrap())
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        let operation = state
            .managed_models
            .submit(&proto::ApplyModelParams {
                id: id.into(),
                path: fixture.display().to_string(),
                expected_sha256: String::new(),
                candidate_sha256: digest.clone(),
            })
            .operation_id
            .unwrap();
        let mut swap = ManagedSwap::start(
            state.managed_models.take().unwrap(),
            &params.policy,
            &state,
            &params_path,
            false,
            crate::DEFAULT_POSITION,
        )
        .unwrap();
        let mut controller = None;
        let mut bringup = Bringup::Limp;
        let mut hold = crate::DEFAULT_POSITION;
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let tick = Tick {
                state: &state,
                intents: &intents,
                controller: &mut controller,
                policy_params: &mut params.policy,
                policy_cfg: &mut cfg,
                slot_errors: &SlotErrors::default(),
                motion_active: false,
                stopping_or_feedback_lost: false,
                bringup: &mut bringup,
                hold: &mut hold,
                last_targets: &crate::DEFAULT_POSITION,
                last_sample: None,
                sensors_read_ns: 0,
                period: Duration::from_millis(20),
                now: Instant::now(),
            };
            let Some(pending) = swap.poll(tick) else {
                break;
            };
            assert!(
                Instant::now() < deadline,
                "model preparation or commit did not finish"
            );
            swap = pending;
            std::thread::sleep(Duration::from_millis(1));
        }
        let status = state.managed_models.status(&operation).unwrap();
        assert_eq!(status.state, "applied", "{:?}", status.error);
        assert!(controller.is_some());
        assert!(state.managed_models.matches_current(id, &digest));
        assert_eq!(
            managed_models::load(&params_path).unwrap()[id].sha256,
            digest
        );
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn policy_writes_reserve_admission_until_the_loop_finishes_or_discards_them() {
        let directory =
            std::env::temp_dir().join(format!("robotd-policy-admission-{}", std::process::id()));
        std::fs::create_dir(&directory).unwrap();
        let path = directory.join("robotd.toml");
        let initial = "[[policy.skill]]\nname = 'first'\npath = 'none'\nduration = 1.0\n";
        std::fs::write(&path, initial).unwrap();
        let intents = Arc::new(Intents::new());
        let state = RobotState::new(&crate::Params::default(), &path, Arc::clone(&intents), None);
        let dispatch = |call| crate::dispatch(&state, &intents, proto::Id::Number(1), call);
        let accepted = |call| {
            dispatch(call)
                .result_as::<proto::IntentResult>()
                .unwrap()
                .accepted
        };
        let request = proto::Call::RobotApplyModel(proto::ApplyModelParams {
            id: "custom_0123456789abcdef0123456789abcdef".into(),
            path: "/test/model".into(),
            expected_sha256: String::new(),
            candidate_sha256: "hash".into(),
        });
        let apply = || {
            dispatch(&request)
                .result_as::<proto::ApplyModelResult>()
                .unwrap()
                .accepted
        };
        let remove = proto::Call::RobotRemoveSkill(proto::SkillNameParams {
            name: "first".into(),
        });
        assert!(accepted(&proto::Call::RobotReloadPolicies));
        assert!(!apply());
        assert!(!accepted(&remove));
        let loading = intents.take_policy_change().unwrap();
        assert!(!apply());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), initial);
        drop(loading);

        assert!(apply());
        let update = state.managed_models.take().unwrap();
        assert!(!accepted(&remove));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), initial);
        state
            .managed_models
            .finish(&update.operation, "failed", Some("cancelled".into()));
        assert!(accepted(&remove));
        assert!(!std::fs::read_to_string(&path).unwrap().contains("first"));
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn replacement_of_an_active_model_waits_for_fresh_feedback_and_a_single_home() {
        let now = Instant::now();
        let mut handoff = Handoff::default();
        let mut bringup = Bringup::Ready;
        assert!(!handoff.ready(true, true, true, &mut bringup, || None, now));
        assert_eq!(bringup, Bringup::Ready);
        let position = [0.1; NUM_JOINTS];
        // A changed driving slot cannot cancel the already-required homing sequence.
        assert!(!handoff.ready(true, false, true, &mut bringup, || Some(position), now));
        assert_eq!(
            bringup,
            Bringup::Homing {
                from: position,
                since: now
            }
        );
        assert!(!handoff.ready(
            true,
            false,
            true,
            &mut bringup,
            || panic!("already homing"),
            now
        ));
        bringup = Bringup::Ready;
        assert!(handoff.ready(true, true, true, &mut bringup, || panic!("homed once"), now));
    }
}
