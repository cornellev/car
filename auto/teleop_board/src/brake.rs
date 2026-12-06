//! On/off brake decision from the requested speed and the board's measured speed.
//!
//! For this revision the brake is either released (0) or fully applied (1): its controllable
//! window is short and noisy, so the node never asks for anything in between. It is also slow,
//! about a second to apply fully, so a decision is held for a while once made instead of
//! chattering with the speed noise:
//! - a stop request (requested speed at or below `STOP_SPEED_MPS`, or negative, since the board
//!   has no reverse) applies it at once, moving or not, and keeps it applied while stopped;
//! - running faster than requested by more than `OVERSPEED_ON_MPS` for `OVERSPEED_PERSIST`
//!   applies it, and it releases once the excess falls under `OVERSPEED_OFF_MPS`;
//! - once applied it stays applied for `MIN_ON`, and once released it stays released for
//!   `MIN_OFF` (a stop request skips `MIN_OFF`).
//!
//! The firmware cuts the throttle while the brake is above 5%, and main.rs sends zero speed
//! while braking, so throttle and brake never fight.
//!
//! shortcut: every constant here is a first guess, not measured. Tune them on the car.

use std::time::{Duration, Instant};

pub const STOP_SPEED_MPS: f32 = 0.15;
pub const OVERSPEED_ON_MPS: f32 = 0.75;
pub const OVERSPEED_OFF_MPS: f32 = 0.25;
pub const OVERSPEED_PERSIST: Duration = Duration::from_millis(300);
pub const MIN_ON: Duration = Duration::from_millis(1500);
pub const MIN_OFF: Duration = Duration::from_millis(500);

#[derive(Debug, Default)]
pub struct BrakeDecision {
    on: bool,
    changed_at: Option<Instant>,
    overspeed_since: Option<Instant>,
}

impl BrakeDecision {
    pub fn is_on(&self) -> bool {
        self.on
    }

    /// `measured_mps` is None when there's no fresh telemetry; only a stop request can then
    /// apply the brake, and an overspeed brake holds until the speed is known again.
    pub fn update(&mut self, now: Instant, requested_mps: f32, measured_mps: Option<f32>) -> bool {
        let stop_requested = requested_mps <= STOP_SPEED_MPS;
        let excess = measured_mps.map(|measured| measured - requested_mps);

        match excess {
            Some(excess) if excess > OVERSPEED_ON_MPS => {
                self.overspeed_since.get_or_insert(now);
            }
            Some(excess) if excess < OVERSPEED_OFF_MPS => self.overspeed_since = None,
            // while released, the excess must stay over OVERSPEED_ON_MPS for the whole of
            // OVERSPEED_PERSIST: one noisy sample over it doesn't start a brake that the
            // hysteresis band below then completes
            Some(_) if !self.on => self.overspeed_since = None,
            None if !self.on => self.overspeed_since = None,
            _ => {} // inside the hysteresis band, or holding while blind
        }
        let overspeed = self
            .overspeed_since
            .is_some_and(|since| now.duration_since(since) >= OVERSPEED_PERSIST);
        let still_overspeed = match excess {
            Some(excess) => excess >= OVERSPEED_OFF_MPS,
            None => true,
        };
        let want = stop_requested || if self.on { still_overspeed } else { overspeed };

        let held = |hold: Duration| {
            self.changed_at
                .is_none_or(|changed| now.duration_since(changed) >= hold)
        };
        if want && !self.on && (stop_requested || held(MIN_OFF)) {
            self.on = true;
            self.changed_at = Some(now);
        } else if !want && self.on && held(MIN_ON) {
            self.on = false;
            self.changed_at = Some(now);
            self.overspeed_since = None;
        }
        self.on
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    #[test]
    fn released_while_driving_at_the_requested_speed() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        for i in 0..100 {
            assert!(!brake.update(
                t + ms(20 * i),
                2.0,
                Some(2.0 + 0.3 * ((i % 3) as f32 - 1.0))
            ));
        }
    }

    #[test]
    fn stop_request_applies_at_once_and_holds_at_standstill() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        assert!(!brake.update(t, 2.0, Some(2.0)));
        assert!(brake.update(t + ms(20), 0.0, Some(2.0)));
        assert!(brake.update(t + ms(5_000), 0.0, Some(0.0)));
        assert!(brake.update(t + ms(6_000), 0.0, None));
    }

    #[test]
    fn negative_speed_is_a_stop_request() {
        let mut brake = BrakeDecision::default();
        assert!(brake.update(Instant::now(), -1.0, Some(1.0)));
    }

    #[test]
    fn stays_on_for_min_on_even_if_the_request_comes_back() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        assert!(brake.update(t, 0.0, Some(1.0)));
        assert!(brake.update(t + ms(200), 2.0, Some(1.0)));
        assert!(brake.update(t + MIN_ON - ms(1), 2.0, Some(1.0)));
        assert!(!brake.update(t + MIN_ON, 2.0, Some(1.0)));
    }

    #[test]
    fn overspeed_must_persist_before_braking() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        // one noisy spike over the margin doesn't brake
        assert!(!brake.update(t, 1.0, Some(2.0)));
        assert!(!brake.update(t + ms(20), 1.0, Some(1.1)));
        assert!(!brake.update(t + ms(400), 1.0, Some(2.0)));
        // the same excess held for OVERSPEED_PERSIST does
        assert!(!brake.update(t + ms(400) + OVERSPEED_PERSIST - ms(1), 1.0, Some(2.0)));
        assert!(brake.update(t + ms(400) + OVERSPEED_PERSIST, 1.0, Some(2.0)));
    }

    #[test]
    fn one_spike_then_a_moderate_excess_does_not_brake() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        assert!(!brake.update(t, 1.0, Some(2.0))); // over OVERSPEED_ON_MPS once
        for i in 1..50 {
            // then inside the band (0.25..0.75 over) for a second
            assert!(!brake.update(t + ms(20 * i), 1.0, Some(1.5)));
        }
    }

    #[test]
    fn overspeed_releases_below_the_off_margin_after_min_on() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        brake.update(t, 1.0, Some(2.0));
        assert!(brake.update(t + OVERSPEED_PERSIST, 1.0, Some(2.0)));
        let on_at = t + OVERSPEED_PERSIST;
        // inside the band (between OFF and ON margins) it stays on
        assert!(brake.update(on_at + MIN_ON + ms(10), 1.0, Some(1.5)));
        assert!(!brake.update(on_at + MIN_ON + ms(30), 1.0, Some(1.1)));
    }

    #[test]
    fn min_off_delays_a_new_overspeed_brake_but_not_a_stop() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        assert!(brake.update(t, 0.0, Some(0.0)));
        let released = t + MIN_ON;
        assert!(!brake.update(released, 2.0, Some(0.0)));
        // overspeed right after release waits for MIN_OFF
        brake.update(released + ms(20), 0.5, Some(2.0));
        assert!(!brake.update(released + ms(20) + OVERSPEED_PERSIST, 0.5, Some(2.0)));
        assert!(brake.update(released + MIN_OFF, 0.5, Some(2.0)));

        let mut brake = BrakeDecision::default();
        assert!(brake.update(t, 0.0, Some(0.0)));
        assert!(!brake.update(released, 2.0, Some(0.0)));
        assert!(brake.update(released + ms(20), 0.0, Some(1.0)));
    }

    #[test]
    fn without_telemetry_only_a_stop_request_brakes() {
        let t = Instant::now();
        let mut brake = BrakeDecision::default();
        for i in 0..50 {
            assert!(!brake.update(t + ms(20 * i), 2.0, None));
        }
        assert!(brake.update(t + ms(2_000), 0.0, None));
    }
}
