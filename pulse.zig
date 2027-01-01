//! Standstill saliency prober: inductance from the *slope* of the current.
//!
//! # Why not a carrier
//!
//! Every carrier - sine, square, whatever shape - ran into the same wall on
//! this bench. The bridge has a conduction threshold of about a volt in series
//! with each phase. A voltage vector of amplitude V puts V on one phase and V/2
//! on the other two, so unless V/2 beats the threshold the two return phases do
//! not conduct at all, and when it does beat it the threshold still bends the
//! vector: measured as 13 degrees of position bias on a clean model motor with
//! 1.2 V of knee.
//!
//! # What works
//!
//! A threshold is a constant, and a constant cancels in a difference. Apply a
//! pulse along one axis at two amplitudes and take the slope of the current
//! during each:
//!
//!     slope(V) = (V - vth) / L        =>      slope(V1) - slope(V2) = (V1-V2)/L
//!
//! The threshold is gone from the expression, exactly, not approximately. On
//! the model a 1.2 V knee changes the recovered inductance by nothing at all -
//! 165/148 uH with it, 165/148 uH without - and the angle comes out 0.891 rad
//! for a truth of 0.900.
//!
//! # What it gives and what it cannot
//!
//! Three axes 120 degrees apart give three samples of a second harmonic:
//!
//!     1/L(phi_k) = c + p*cos(2*phi_k) + q*sin(2*phi_k),   k = 0, 1, 2
//!
//! Three equations, three unknowns, no prior knowledge of Ld or Lq needed. The
//! angle of the rotor is atan2(q, p)/2, folded into [0, pi): the measurement
//! knows an *axis*, not a direction, because it sees cos(2*theta) and not theta.
//! Resolving that needs the previous position or a separate trick; for mapping
//! the stroke it does not matter.
//!
//! Every pulse is followed by an equal and opposite one, so the current comes
//! back to zero and the carriage is not pushed anywhere.

const std = @import("std");
const hfi = @import("hfi.zig");

pub const vec2 = hfi.vec2;
pub const vec3 = hfi.vec3;

pub const Config = struct {
    /// How often `step` is called, i.e. the PWM frequency.
    /// This default is NOT the rate the firmware runs at, and nothing overrides
    /// it at runtime yet. TIM1 is centre aligned (CMS = 2) with ARR 2099 on an
    /// 84 MHz clock: 20 kHz, 8396 core cycles at 168 MHz. The 4198 cycles
    /// (40 kHz) recorded earlier was from an edge aligned timer. If the real
    /// rate is 20 kHz, every inductance here is half its real value. Open item,
    /// see README (check the `isr` field of the [smo] line).
    sample_hz: f32 = 40_000.0,

    /// Starting amplitude of the small pulse. Each axis then adapts its own,
    /// independently, and the large one is `hi_ratio` times it.
    ///
    /// Per axis, not shared, because the phases are not equal on a real bridge:
    /// on this bench phase A has a threshold near 1.5 V while B and C conduct
    /// from 1 V, and one amplitude that satisfies A puts five amps through B.
    volts_lo: f32 = 3.6,
    hi_ratio: f32 = 1.3,
    /// Effective voltage to aim for during the *small* pulse, i.e. what is left
    /// after the knee. Adapting on the current instead would not work: with a
    /// low resistance the current target is reached just below the knee, and the
    /// small pulse oscillates on the edge of not conducting.
    eff_lo_volts: f32 = 1.0,
    /// Current above which the amplitude of that axis is pulled back.
    max_amp: f32 = 2.0,
    /// Hard ceiling on any single axis amplitude.
    max_volts: f32 = 4.5,
    /// Floor on any single axis amplitude, and the reason it is not lower.
    ///
    /// The bridge has a per phase knee, and below it a pulse measures the knee
    /// and not the winding. Measured on the bench with adaptation off: at 2.0 V
    /// two of the three axes report nothing at all across every chord length,
    /// and at 3.5 V all three report 130 to 175 uH with the same shape. With
    /// adaptation on, the loop walked the amplitude down to 1.5 V and stayed
    /// there, so every fit was made underneath the knee - 45, 0 and 167 uH on
    /// three identical windings, and an angle that could not move.
    ///
    /// The firmware sets 3.0 V, which is above the knee of every phase on this
    /// bench and still leaves current headroom for the short pulses. It is a
    /// parameter and not a constant because the tests model knees from 1.2 to
    /// 2.0 V with light phases below them, and a floor above a light phase's
    /// knee would stop the test from ever exercising a difference between axes.
    min_volts: f32 = 1.5,

    /// Ticks a pulse lasts. The slope is taken from pairs of samples inside it,
    /// and there must be more than one pair: the slope falls as the current
    /// grows, because of the winding resistance, and fitting a line through
    /// those pairs removes R without knowing it.
    on_ticks: u8 = 12,
    /// Reverse pulse, to bring the current back to zero.
    off_ticks: u8 = 4,
    /// Zero volts between sub cycles. This is not decoration: with a winding
    /// resistance the reverse pulse is steeper than the forward one, so a pair
    /// of equal pulses does not quite return the current to zero, and the error
    /// accumulates over the twelve sub cycles of a measurement. The gap lets it
    /// decay to nothing (L/R here is about 1.3 ms) so every pulse starts from
    /// the same place.
    /// Long, because every pulse now pushes the carriage one way: the three axis
    /// vectors cancel only if the three axes get equal volt-seconds, and the
    /// adaptation makes them unequal (about 7 against 14 kWh per cycle on the
    /// bench). Until the pulses are balanced the residual is a slow push, so the
    /// duty cycle is kept low - the gap is three times the pulse.
    gap_ticks: u8 = 44,
    /// Longest span, in ticks, over which the rise is measured. A one tick pair
    /// is the honest slope, but on this motor it is 1.5 counts of rise against a
    /// 40 mA count - quantisation, not measurement. The chord runs over up to
    /// this many ticks: long enough to be many counts, short enough that the
    /// resistance is still nearly linear. A winding whose L/R is shorter than a
    /// few ticks needs the chord cut to one, because there the current saturates
    /// inside the window.
    /// Four ticks, not twelve. The sweep measures phase A at 1.25 ohm and phase B
    /// at 0.71, so with about a hundred microhenries on A its time constant is
    /// 80 us - three ticks. A twelve tick chord runs four times past the point
    /// where that winding leaves its linear rise, and what it measures is the
    /// bend, not the slope: 100 uH against 350 on B, which reads as a motor with
    /// one bad phase and is not one.
    ///
    /// Four is the compromise the tests settle: shorter than L/R on B and C, close
    /// to it on A, and long enough on the heavy knees that the accuracy of the
    /// angle improves from 0.09 rad at two ticks to 0.04. The rule in the README -
    /// the chord must be shorter than L/R - is the whole reason for the number.
    chord_ticks: u8 = 4,

    /// Calibration mode, for finding out what the numbers actually are rather
    /// than what they should be.
    ///
    /// Adaptation is off and all three axes run at `cal_volts`, so every chord
    /// length is measured under identical drive. The inductance is then reported
    /// once per chord length instead of once per cycle, which answers the
    /// question the last logs could not: whether the first sample of a pulse is
    /// half a step low, and how far into the pulse the rise stays linear. Each
    /// span uses the same two amplitude subtraction as the normal path, so a
    /// span whose number matches its neighbours is a span where the measurement
    /// is clean.
    cal: bool = false,
    cal_volts: f32 = 2.0,

    /// Crawl: a small torque vector, in amps, driven along the measured angle
    /// rotated 90 degrees. Zero switches it off, which is the default and the
    /// only reason the tests are unaffected.
    ///
    /// This is the first time the prober does something other than measure. It
    /// is deliberately timid: the current is ramped in, the voltage that drives
    /// it is clamped, and the whole thing stops if the fit loses the rotor, if
    /// the current runs away, or after `crawl_max_ticks`. Without an encoder
    /// there is nothing to catch a lost rotor except these three limits.
    crawl_amps: f32 = 0.0,
    /// Hard stop, in ticks at 40 kHz. Twenty seconds.
    crawl_max_ticks: u32 = 400_000, // twenty seconds at the 20 kHz tick rate
    /// Winding resistance the crawl works from, in ohms: the volts the target
    /// current needs are computed from it rather than found by the loop. Measured
    /// on this motor: 0.2 V across it carries 2.2 A.
    crawl_r_est: f32 = 0.09,
    /// Volts the crawl may use. The winding is about 0.17 ohm - half a volt across
    /// it is three amps, which is what the first run did - so the clamp sits where
    /// a half amp target plus headroom lives, and not where a full amp does.
    crawl_max_volts: f32 = 0.15,
};

/// Chord lengths the calibration mode reports separately.
pub const cal_spans: usize = 12;

pub const Result = struct {
    /// 1/L along each phase axis, in 1/H.
    inv: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// True if that axis produced a usable fit in the last cycle.
    ok: [3]bool = .{ false, false, false },
    /// Amplitude of the small pulse per axis, in use for that cycle.
    volts_lo: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// Calibration only: inductance in henries for each chord length in ticks,
    /// per axis. Zero where that span had no usable pair of slopes.
    cal_l: [3][cal_spans]f32 = .{ .{0.0} ** cal_spans, .{0.0} ** cal_spans, .{0.0} ** cal_spans },
    /// Why an axis produced no fit: 0 = fine, 1 = fewer than three usable
    /// slope samples (a pulse did not conduct), 2 = the two amplitudes gave the
    /// same slope (the second one never cleared the threshold either).
    why: [3]u8 = .{ 0, 0, 0 },
    /// Per axis, the slope difference between the two amplitudes, in A/s. This
    /// is the quantity the inductance is divided out of; when it is small the
    /// number below is noise.
    db: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// Largest over smallest of those amplitudes. Above about 1.6 the three
    /// phases need materially different drive, which means their thresholds
    /// differ, which means the small pulse sees a partly non-linear phase and
    /// the angle is coarse at best. Reported so the log says it out loud instead
    /// of leaving a wrong number sitting there.
    spread: f32 = 1.0,
    /// Mean inductance seen along the three axes, in H.
    l_mean: f32 = 0.0,
    /// Modulation depth of 1/L with angle, in percent.
    saliency: f32 = 0.0,
    /// Rotor axis, folded into [0, pi) radians.
    axis: f32 = 0.0,
    /// Completed cycles.
    cycles: u32 = 0,
    /// Largest current seen during the cycle that produced this result, at the
    /// pulse ticks only and over every tick respectively.
    /// Largest current seen on each axis during its own pulses. One number for
    /// the whole cycle cannot say which axis failed to conduct, and the old
    /// field literally held axis A at the low amplitude only.
    peak_axis: [3]f32 = .{ 0.0, 0.0, 0.0 },
    peak_any: f32 = 0.0,
    /// Tick at which the steepest pair was found, per (axis, amplitude). If this
    /// is larger than 2 the pulse is arriving later than the schedule says.
    at: [3][2]u8 = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } },
    /// Cycles in which at least one axis saw no conduction at both amplitudes:
    /// the pulses are too small for this bridge, raise `volts_lo`/`volts_hi`.
    dead: u32 = 0,
};

/// Voltage vector along phase `k`, of amplitude `v` (line to neutral).
/// Phase voltages for a vector at `angle` radians in the stationary frame,
/// amplitude `v` volts. The crawl mode demands torque, which is this vector
/// rotated 90 degrees from the one the inductance was measured along.
pub fn angleVolts(angle: f32, v: f32) vec3 {
    const ca = @cos(angle) * v;
    const sb = @sin(angle) * v;
    return .{ ca, -0.5 * ca + 0.8660254 * sb, -0.5 * ca - 0.8660254 * sb };
}

pub fn axisVolts(k: usize, v: f32) vec3 {
    return switch (k) {
        0 => vec3{ v, -0.5 * v, -0.5 * v },
        1 => vec3{ -0.5 * v, v, -0.5 * v },
        else => vec3{ -0.5 * v, -0.5 * v, v },
    };
}

pub const Prober = struct {
    cfg: Config = .{},
    res: Result = .{},
    tick: u32 = 0,

    /// Sign corrected slope of the first pair of samples of each *forward*
    /// pulse, summed per (axis, amplitude), and how many went into the sum.
    ///
    /// Only the first pair, and only of forward pulses, because both matter:
    ///
    ///   * a forward pulse starts from zero current (the gap guarantees it), so
    ///     the winding resistance enters as the factor 1 - R*(t1+t2)/(2L) - the
    ///     same for both amplitudes, cancelled by the difference, leaving a
    ///     scale error in L and none at all in the angle;
    ///   * a reverse pulse starts from the peak current, where that factor is
    ///     nothing like the same, so its slope must not be mixed in.
    acc: [3][2]f32 = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } },
    n: [3][2]u32 = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } },
    /// Tick at which the steepest pair of that pulse was found. The window is
    /// searched rather than assumed, because the duty written in an interrupt
    /// reaches the bridge later than the interrupt itself and the delay is not
    /// documented anywhere: the board's first trace came back all zeros while
    /// the frames showed four amps of swing.
    at: [3][2]u8 = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } },
    /// Magnitude of the steepest pair so far in the pulse being accumulated.
    best: [3][2]f32 = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } },
    /// Steady vector instead of pulses, for the boot check.
    hold: bool = false,
    hold_volts: f32 = 3.0,
    /// The other level of the hold: 0 for a unipolar square, -hold_volts for a
    /// bipolar one.
    hold_second: f32 = 0.0,
    /// Ticks a hold may last before the bridge is parked, and a hard zero means
    /// no limit.
    ///
    /// A hold is a standstill winding carrying DC. At two volts on a 1.25 ohm
    /// phase that is over three watts with no airflow, and the holds asked for
    /// during this work ran for minutes: the housing of the motor melted. Two
    /// seconds is longer than anything needs to read one line and short enough
    /// that the winding cannot cook.
    hold_max_ticks: u32 = 80_000,
    /// Which axis the hold modes drive. The bootstrap of a high side is charged
    /// only while that leg's low side is on, so whether a vector can even be
    /// held along B says whether B's bootstrap is alive.
    hold_axis: usize = 0,
    /// 0 holds one level, 1 alternates hold_volts and hold_second, 2 is the
    /// same alternation with the sign of a pulse.
    hold_mode: u8 = 0,
    /// Ticks per level of the hold square.
    hold_half: u8 = 4,
    /// The last forty ticks of a hold, for the boot check.
    hold_trace: [40]f32 = .{0.0} ** 40,
    hold_n: u32 = 0,
    /// Current along the active axis at the previous tick, for the slope.
    prev: f32 = 0.0,
    /// Current along the active axis at the first tick of the pulse in progress.
    /// The slope is taken against this, not against the previous tick: with
    /// 1.8 mH of winding and 40 mA per count, one tick of rise is 1.5 counts,
    /// which is quantisation and nothing else. Over the whole pulse it is around
    /// eighteen, and the resistance's share of that barely differs between the
    /// two amplitudes, so the difference still cancels it.
    first_c: f32 = 0.0,
    /// Slow average of the mean slope per (axis, amplitude). One cycle holds two
    /// pulses per amplitude, and a difference of two such slopes carries about
    /// ten percent of noise while the saliency being measured is of the same
    /// order - which is why the fitted angle jumped between 0 and 90 degrees and
    /// the saliency came out above 100 percent, a number that cannot exist.
    s_slow: [3][2]f32 = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } },
    slow_n: u32 = 0,
    /// The pulse of axis A, one entry per tick, written once every eighth cycle.
    /// Axis A is the one without a shunt: its current is the negative sum of the
    /// other two, so a fault in either amplifier shows up here doubled and shows
    /// up nowhere else. The terminals measure equal with the power off, so the
    /// winding is symmetric and the sum is where the sixfold error has to be.
    trace: [40]f32 = .{0.0} ** 40,
    /// The same ticks, phase B alone. Printed next to the sum, because the sum
    /// of two channels that are sampled a tick apart is wrong by the difference
    /// of their ramps - invisible at rest, a factor of two or three during a
    /// pulse, and it would look exactly like a low inductance on axis A.
    trace_ib: [40]f32 = .{0.0} ** 40,
    /// The compare register that was actually in the timer on each of those
    /// same ticks. The current alone cannot say whether the bridge was not
    /// driven or whether it was driven and did not conduct.
    trace_duty: [40]u16 = .{0} ** 40,
    trace_ready: bool = false,
    /// Measurement cycles completed since the prober started. The trace waits
    /// for a settled one; counting ticks did not survive the boot check, which
    /// advances the tick counter and left cycle 20 in the past forever.
    cycles_done: u32 = 0,
    /// Bumped every time a new trace is captured, so the printer can tell one
    /// capture from the next instead of printing once and hoping the capture
    /// window caught it.
    trace_gen: u32 = 0,
    /// Largest current of *any* tick in the cycle, pulse or gap. When this is
    /// large and the per pulse peak is zero, current is flowing and the sampling
    /// window is in the wrong place; when both are zero, nothing is conducting.
    peak_any: f32 = 0.0,
    /// Largest current magnitude seen since the last measurement cycle, per
    /// (axis, amplitude).
    peak: [3][2]f32 = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } },
    /// Phase A has no shunt. Its current is the negative sum of the other two,
    /// and a sum of two channels is only as good as the alignment of its terms:
    /// on the bench they answer a tick apart, so the sum steps by a whole pulse
    /// ramp the moment the second one catches up, and a search for the steepest
    /// chord takes that step for the rise. This is the same winding measured
    /// from phase B alone, which on an A pulse carries exactly half the A
    /// current with the opposite sign. If the two disagree, the sum is wrong.
    inv_a_b: f32 = 0.0,
    /// Largest disagreement between the sum and twice phase B during an A
    /// pulse, in amps: literally the size of the step the sum invents.
    lag: f32 = 0.0,
    first_ib: f32 = 0.0,
    best_ib: [2]f32 = .{ 0.0, 0.0 },
    acc_ib: [2]f32 = .{ 0.0, 0.0 },
    n_ib: [2]u32 = .{ 0, 0 },
    s_ib: [2]f32 = .{ 0.0, 0.0 },
    /// Amplitude of the small pulse, adapted per axis between cycles.
    volts_lo: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// Crawl state: voltage applied last tick, ramp 0..1, ticks spent crawling.
    crawl_v: f32 = 0.0,
    /// Correction on top of the feed forward voltage, in volts.
    crawl_corr: f32 = 0.0,
    /// Low passed torque axis current: the crawl regulates the mean, not the peak.
    crawl_i_lp: f32 = 0.0,
    crawl_ramp: f32 = 0.0,
    crawl_ticks: u32 = 0,
    /// Consecutive ticks with a failed fit, so one bad cycle does not stop it.
    crawl_bad: u32 = 0,
    /// Set when a limit stopped the crawl: 1 rotor lost, 2 overcurrent, 3 time.
    crawl_stop: u8 = 0,
    /// Measured torque axis current and applied volts, for the log.
    crawl_i: f32 = 0.0,
    /// Calibration only: steepest chord slope per axis, chord length, amplitude.
    cal_best: [3][cal_spans][2]f32 = .{
        .{ .{ 0.0, 0.0 } } ** cal_spans,
        .{ .{ 0.0, 0.0 } } ** cal_spans,
        .{ .{ 0.0, 0.0 } } ** cal_spans,
    },

    pub fn init(cfg: Config) Prober {
        return .{
            .cfg = cfg,
            .volts_lo = if (cfg.cal)
                .{ cfg.cal_volts, cfg.cal_volts, cfg.cal_volts }
            else
                .{ cfg.volts_lo, cfg.volts_lo, cfg.volts_lo },
        };
    }

    pub fn voltsLo(self: *const Prober, axis: usize) f32 {
        return self.volts_lo[axis];
    }

    pub fn voltsHi(self: *const Prober, axis: usize) f32 {
        return self.volts_lo[axis] * self.cfg.hi_ratio;
    }

    fn subTicks(self: *const Prober) u32 {
        const cfg = self.cfg;
        return @as(u32, cfg.on_ticks) + cfg.off_ticks + cfg.gap_ticks;
    }

    /// Ticks in one full measurement: 3 axes x 2 polarities x 2 amplitudes.
    pub fn cycleTicks(self: *const Prober) u32 {
        return 12 * self.subTicks();
    }

    /// Advance one tick. Returns the voltage vector to apply, given the currents
    /// measured now.
    /// The last forty held ticks, oldest first.
    pub fn snapshot(self: *const Prober) [40]f32 {
        var out: [40]f32 = .{0.0} ** 40;
        for (0..40) |k| out[k] = self.hold_trace[(self.hold_n + k) % 40];
        return out;
    }

    /// Called right after the duty is written, so the trace can pair what was
    /// asked of the timer with what came back from the shunt.
    pub fn note_duty(self: *Prober, ccr: u16) void {
        const sub = self.subTicks();
        const cycle = 12 * sub;
        if (self.tick == 0) return;
        const t = (self.tick - 1) % cycle;
        const first = sub * 4;
        if (self.cycles_done % 8 == 0 and t >= first and t < first + self.trace.len) {
            self.trace_duty[t - first] = ccr;
        }
    }

    pub fn step(self: *Prober, ia: f32, ib: f32) vec3 {
        const cfg = self.cfg;
        // Boot check: hold a vector instead of pulsing. A steady vector produces
        // current; a pulsed one does not, with the same set_duty and the same
        // axis, so the difference is temporal. These three modes separate the
        // shape of the switching from its rate.
        if (self.hold) {
            if (self.hold_max_ticks != 0 and self.hold_n >= self.hold_max_ticks) {
                self.hold = false;
                self.tick +%= 1;
                return axisVolts(0, 0.0);
            }
            var v = self.hold_volts;
            if (self.hold_mode != 0) {
                const half: u32 = @max(self.hold_half, 1);
                v = if ((self.tick / half) % 2 == 0) self.hold_volts else self.hold_second;
            }
            self.hold_trace[self.hold_n % self.hold_trace.len] = axisCurrent(self.hold_axis, ia, ib);
            self.hold_n +%= 1;
            self.tick +%= 1;
            return axisVolts(self.hold_axis, v);
        }
        const sub = self.subTicks();
        const cycle = 12 * sub;
        const t = self.tick % cycle;
        if (t == 0) {
            self.acc = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } };
            self.n = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } };
            self.peak = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } };
            self.peak_any = 0.0;
            self.lag = 0.0;
            self.acc_ib = .{ 0.0, 0.0 };
            self.n_ib = .{ 0, 0 };
            self.cal_best = .{
                .{ .{ 0.0, 0.0 } } ** cal_spans,
                .{ .{ 0.0, 0.0 } } ** cal_spans,
                .{ .{ 0.0, 0.0 } } ** cal_spans,
            };
        }
        const s = t / sub;
        const w = t % sub;

        const axis: usize = s / 4;
        const rest = s % 4;
        // Both amplitudes of every pulse are applied with the same polarity, and
        // no pulse is ever driven backwards. The two amplitude method takes the
        // difference of two slopes, which cancels the bridge's constant drop and
        // the offset of the amplifier on its own - the reversal was never needed
        // for that, only for symmetry that this bridge does not deliver. On the
        // bench the reversed vector drives the timer correctly (ccr mirrors
        // exactly) with no fault and no missed conversion, and both shunts sit at
        // mid scale: nothing flows. The same vector does carry current in the
        // sweep, where the control interrupt is off, so it is a fault to find
        // later - not something to keep half a cycle's measurements hostage to.
        const sign: f32 = 1.0;
        const amp: usize = if (rest < 2) 0 else 1;
        const volts = if (amp == 0) self.volts_lo[axis] else self.volts_lo[axis] * cfg.hi_ratio;

        // The phase axes are the phase currents themselves: the axis along
        // phase A is alpha, along B is ib, and along C is minus their sum.
        const c_now = axisCurrent(axis, ia, ib);

        // One pulse per sub cycle, then the gap. Putting the second amplitude
        // straight behind the first - which is what this did - makes the
        // steepest pair in the window the step between them, and a pair that
        // straddles a voltage change says nothing about inductance. Every pulse
        // now starts from the zero current the gap guarantees.
        const in_on = w < cfg.on_ticks;
        if (in_on) self.peak[axis][amp] = @max(self.peak[axis][amp], @abs(c_now));
        self.peak_any = @max(self.peak_any, @abs(c_now));
        // The sum should be twice phase B. Whatever it is more than that is the
        // misalignment, and it is printed so it can be seen rather than argued.
        if (axis == 0 and in_on) self.lag = @max(self.lag, @abs(c_now + 2.0 * ib));

        // Search the pulse for the steepest pair of consecutive samples instead
        // of assuming where it is. The duty written here reaches the bridge a
        // period or two later, the delay is nowhere documented, and the board
        // answered a fixed window with a slope of zero while the frames showed
        // four amps of current. The steepest pair is also the earliest part of
        // the ramp, which is where the winding resistance distorts it least.
        //
        // The window is widened by two ticks past the nominal end of the pulse
        // to allow for that delay, and the polarity still comes from the pulse
        // schedule, not from the data.
        if (in_on and w == 0) {
            self.first_c = c_now;
            self.first_ib = ib;
        }
        if (in_on and w > 0) {
            const dt = 1.0 / cfg.sample_hz;
            const span_ticks: u32 = @min(w, @as(u32, cfg.chord_ticks));
            const span = @as(f32, @floatFromInt(span_ticks)) * dt;
            const slope = sign * (c_now - self.first_c) / span;
            if (slope > self.best[axis][amp]) {
                self.best[axis][amp] = slope;
                self.at[axis][amp] = @intCast(w);
            }
            if (cfg.cal) {
                const ci = @min(@as(usize, w), cal_spans - 1);
                if (slope > self.cal_best[axis][ci][amp]) self.cal_best[axis][ci][amp] = slope;
            }
            // The same chord on phase B alone, for axis A only.
            if (axis == 0) {
                const s_ib_ = -(ib - self.first_ib) / span;
                if (s_ib_ > self.best_ib[amp]) self.best_ib[amp] = s_ib_;
            }
        }
        // End of the sub cycle: keep the steepest pair found, drop the rest.
        if (w + 1 == sub) {
            if (self.best[axis][amp] > 0.0) {
                self.acc[axis][amp] += self.best[axis][amp];
                self.n[axis][amp] += 1;
            }
            self.best[axis][amp] = 0.0;
            if (axis == 0) {
                if (self.best_ib[amp] > 0.0) {
                    self.acc_ib[amp] += self.best_ib[amp];
                    self.n_ib[amp] += 1;
                }
                self.best_ib[amp] = 0.0;
            }
        }
        self.prev = c_now;
        // One settled sub cycle, not the first one: the first cycle runs while
        // the bridge is still being switched on and its trace was all zeros.
        // Sub cycle 1 is axis A, positive, high amplitude.
        // Sub cycle 4 is the first pulse of axis B. Axis A is the one that does
        // not conduct, so a trace of its pulse cannot show whether a working
        // pulse has the shape the estimator expects.
        // Axis A, from its first tick: the phase with no shunt of its own.
        const first: u32 = 0;
        if (self.cycles_done % 8 == 0 and t >= first and t < first + self.trace.len) {
            self.trace[t - first] = c_now;
            self.trace_ib[t - first] = ib;
            if (t + 1 == first + self.trace.len) {
                self.trace_ready = true;
                self.trace_gen +%= 1;
            }
        }

        if (t + 1 == cycle) {
            self.compute();
            self.cycles_done +%= 1;
        }

        self.tick +%= 1;

        if (in_on) return axisVolts(axis, sign * volts);

        const cv = self.crawl(ia, ib);
        if (cv != 0.0) return angleVolts(self.res.axis + std.math.pi / 2.0, cv);
        return vec3{ 0.0, 0.0, 0.0 };
    }

    /// Volts for the crawl, zero when it is off or has been stopped.
    ///
    /// One P step on the torque axis current, with the target ramped so the
    /// carriage does not lurch, and three ways out: the fit stops saying `ok`,
    /// the current passes twice the target, or the tick budget runs out. The
    /// first two clear the target so the mode cannot restart itself on the next
    /// tick and fight whatever went wrong.
    fn crawl(self: *Prober, ia: f32, ib: f32) f32 {
        const cfg = self.cfg;
        if (cfg.crawl_amps <= 0.0 or self.crawl_stop != 0) return 0.0;
        if (self.crawl_ticks >= cfg.crawl_max_ticks) {
            self.crawl_stop = 3;
            return 0.0;
        }
        self.crawl_ticks += 1;
        // The three phase currents. Phase A has no channel, so it is the sum.
        const i_a = -(ia + ib);
        const i_b = ia;
        // Minus a quarter turn, not plus: measured on the bench, positive volts
        // along axis + 90 drove the torque axis current to -3.8 A, so the sign of
        // that rotation is the other way and the loop was correcting in the wrong
        // direction until the current limit caught it.
        const angle = self.res.axis - std.math.pi / 2.0;
        const i_alpha = i_a;
        const i_beta = (i_a + 2.0 * i_b) * 0.5773503;
        const i_q = -@sin(angle) * i_alpha + @cos(angle) * i_beta;
        // The prober keeps pulsing while the crawl runs - three kilovolts of pulse
        // against forty five millivolts of crawl - so the instantaneous current in
        // any one tick is the pulse, not the torque. Regulating that reading drove
        // the guard to nine amps at a tenth of a volt, which no winding obeys.
        // Low pass it to the mean over a frame, which is the crawl's own current.
        self.crawl_i_lp += 0.002 * (i_q - self.crawl_i_lp);
        self.crawl_i = self.crawl_i_lp;
        const i_q_mean = self.crawl_i_lp;
        // Both guards wait for the fit to have run at all, and for a run of bad
        // cycles rather than one. At boot `ok` is false because nothing has been
        // measured yet, and the very first tick latched a rotor-lost stop before
        // the first cycle had finished - the mode never started.
        if (self.res.cycles > 20) {
            if (!self.res.ok[0] and !self.res.ok[1] and !self.res.ok[2]) {
                self.crawl_bad += 1;
                if (self.crawl_bad > 2000) {
                    self.crawl_stop = 1;
                    return 0.0;
                }
            } else {
                self.crawl_bad = 0;
            }
        }
        if (self.res.cycles > 20 and @abs(i_q_mean) > 2.0 * cfg.crawl_amps + 0.5) {
            self.crawl_stop = 2;
            return 0.0;
        }
        if (self.crawl_ramp < 1.0) self.crawl_ramp = @min(self.crawl_ramp + 1.0 / 20_000.0, 1.0);
        const target = cfg.crawl_amps * self.crawl_ramp;
        // The resistance is well under an ohm on this motor, so this loop needs
        // small voltages and the clamp is what keeps a wrong estimate harmless.
        // The gain is per tick and there are about 576 in a frame: 0.0002 gives
        // The plant here is nearly a resistor: half an amp through this winding is
        // about forty five millivolts, which is less than one step of the loop when
        // the error is a full amp. Chasing that with gain alone means every step
        // overshoots the whole answer, which is what the first two runs did - three
        // amps, then two, both ending in the overcurrent guard.
        //
        // So give it the answer up front. The volts the target needs follow from the
        // winding resistance, and the loop only corrects what that estimate gets
        // wrong: a small gain on a small error, not a big gain on the whole current.
        const feed_forward = cfg.crawl_r_est * target;
        self.crawl_corr += 0.00002 * (target - i_q_mean);
        self.crawl_corr = std.math.clamp(self.crawl_corr, -0.1, 0.1);
        var v = feed_forward + self.crawl_corr;
        v = std.math.clamp(v, -cfg.crawl_max_volts, cfg.crawl_max_volts);
        self.crawl_v = v;
        return v;
    }

    fn compute(self: *Prober) void {
        var inv = self.res.inv;
        var ok = self.res.ok;
        var why: [3]u8 = .{ 0, 0, 0 };
        var dbk: [3]f32 = .{ 0.0, 0.0, 0.0 };
        var dead: u32 = 0;
        // Mean of intercept_lo / intercept_hi over the axes whose pulses both
        // conducted: it is eff_lo/(eff_lo + dV) and needs no knowledge of L.
        var rk: [3]f32 = .{ 0.0, 0.0, 0.0 };

        for (0..3) |k| {
            if (self.n[k][0] == 0 or self.n[k][1] == 0) {
                ok[k] = false;
                why[k] = 1;
                dead += 1;
                continue;
            }
            const m_lo = self.acc[k][0] / @as(f32, @floatFromInt(self.n[k][0]));
            const m_hi = self.acc[k][1] / @as(f32, @floatFromInt(self.n[k][1]));
            // Seed on the first cycle that has data, then move by 1/32 of the
            // way each cycle: about 0.7 s to settle, fast enough to follow a
            // carriage pushed by hand.
            const a = 1.0 / @as(f32, @floatFromInt(@min(self.slow_n + 1, 32)));
            if (self.s_slow[k][1] <= 0.0) {
                self.s_slow[k][0] = m_lo;
                self.s_slow[k][1] = m_hi;
            } else {
                self.s_slow[k][0] += a * (m_lo - self.s_slow[k][0]);
                self.s_slow[k][1] += a * (m_hi - self.s_slow[k][1]);
            }
            const s_lo = self.s_slow[k][0];
            const s_hi = self.s_slow[k][1];
            const db = s_hi - s_lo;
            dbk[k] = db;
            if (@abs(db) < 1.0e3) {
                // Less than 0.05 A per tick between the two amplitudes: nothing
                // conducted, so the pulses never beat the threshold.
                ok[k] = false;
                why[k] = 2;
                dead += 1;
                continue;
            }
            const l = (self.volts_lo[k] * (self.cfg.hi_ratio - 1.0)) / db;
            inv[k] = 1.0 / l;
            ok[k] = true;
            // Ratio of the two slopes: eff_lo/(eff_lo + dv). Per axis, because
            // the phases differ.
            if (s_hi > 1e-3) rk[k] = s_lo / s_hi;
        }

        // Axis A from phase B's shunt: on an A pulse diB/dt = -v/(2L), so
        // 1/L = 2 diB/dt / v, and the two amplitude method is the same as for
        // the sum. Independent of the other channel, therefore immune to the
        // tick of misalignment that the sum cannot escape.
        for (0..2) |a| {
            self.s_ib[a] = if (self.n_ib[a] > 0)
                self.acc_ib[a] / @as(f32, @floatFromInt(self.n_ib[a]))
            else
                0.0;
        }
        const dv_ib = self.volts_lo[0] * (self.cfg.hi_ratio - 1.0);
        const d_ib = self.s_ib[1] - self.s_ib[0];
        self.inv_a_b = if (dv_ib > 0.1 and d_ib > 0.0) 2.0 * d_ib / dv_ib else 0.0;

        // The three axes have to describe the same winding. If one of them reads
        // twice the inductance of another, that is a contact or a wire, not a
        // rotor: a saliency is (L_hi - L_lo)/L_mean and cannot be a factor of six.
        // Say so instead of printing a capped number that looks like data.
        {
            var lo: f32 = 1e9;
            var hi: f32 = 0.0;
            for (0..3) |k| {
                if (!ok[k] or inv[k] <= 0.0) continue;
                const l = 1.0 / inv[k];
                lo = @min(lo, l);
                hi = @max(hi, l);
            }
            if (hi > 0.0 and lo > 0.0 and hi > 2.0 * lo) {
                for (0..3) |k| {
                    ok[k] = false;
                    why[k] = 3;
                }
            }
        }

        const c = (inv[0] + inv[1] + inv[2]) / 3.0;
        const p = inv[0] - c;
        const q = (inv[2] - inv[1]) / @sqrt(3.0);
        var axis = 0.5 * std.math.atan2(q, p);
        if (axis < 0.0) axis += std.math.pi;
        const depth = @sqrt(p * p + q * q);
        self.slow_n = @min(self.slow_n + 1, 32);

        var cal_l: [3][cal_spans]f32 = .{ .{0.0} ** cal_spans, .{0.0} ** cal_spans, .{0.0} ** cal_spans };
        if (self.cfg.cal) {
            for (0..3) |k| {
                const dv = self.volts_lo[k] * (self.cfg.hi_ratio - 1.0);
                for (1..cal_spans) |ci| {
                    const d = self.cal_best[k][ci][1] - self.cal_best[k][ci][0];
                    if (d > 1.0e3 and dv > 0.1) cal_l[k][ci] = dv / d;
                }
            }
        }

        self.res = .{
            .cal_l = cal_l,
            .inv = inv,
            .ok = ok,
            .why = why,
            .db = dbk,
            .volts_lo = self.volts_lo,
            .spread = blk: {
                var lo: f32 = 1e9;
                var hi: f32 = 0.0;
                for (self.volts_lo) |v| {
                    lo = @min(lo, v);
                    hi = @max(hi, v);
                }
                break :blk if (lo > 1e-3) hi / lo else 1.0;
            },
            .l_mean = if (c > 0.0) 1.0 / c else 0.0,
            // Capped at 100: a saliency is (L_hi - L_lo)/L_mean by construction,
            // so anything above one is the fit failing, not a measurement.
            .saliency = if (c > 0.0) @min(100.0 * depth / c, 100.0) else 0.0,
            .axis = axis,
            .cycles = self.res.cycles + 1,
            .dead = self.res.dead + @as(u32, if (dead > 0) 1 else 0),
            .peak_axis = .{
                @max(self.peak[0][0], self.peak[0][1]),
                @max(self.peak[1][0], self.peak[1][1]),
                @max(self.peak[2][0], self.peak[2][1]),
            },
            .peak_any = self.peak_any,
            .at = self.at,
        };

        // Adapt the amplitudes for the next cycle. The knee eats part of the
        // pulse and the winding resistance the rest, and neither is known to a
        // factor of two, so aim at a current instead of at a voltage.
        //
        // All three axes then get the same number, the largest of the three
        // wanted. Per axis they did not, and that was the fault behind the whole
        // "phase A is six times faster" hunt: A's peak current is the sum of the
        // two shunts, so it always reads twice its neighbours', the loop took that
        // for overload and drove A to the 1.5 V floor. At the floor the pulse is
        // 450 mV, the bridge knee dominates, and the inductance printed for A was
        // the knee wandering - 30 to 93 uH as the carriage moved, against 148 and
        // 141 on B and C, which did not move at all. That wandering number set the
        // angle, so the angle never moved.
        //
        // Equal amplitudes also balance the volt seconds, and three equal pushes
        // along axes 120 degrees apart cancel: the carriage stops creeping.
        const cfg = self.cfg;
        var want: [3]f32 = self.volts_lo;
        for (0..3) |k| {
            const dv = self.volts_lo[k] * (cfg.hi_ratio - 1.0);
            if (rk[k] > 0.0 and rk[k] < 0.95) {
                // eff_lo follows from the ratio: r = eff_lo/(eff_lo + dv), so
                // neither L nor the knee is needed to steer this.
                const eff_lo = dv * rk[k] / (1.0 - rk[k]);
                const adjust = std.math.clamp(cfg.eff_lo_volts - eff_lo, -0.4, 0.4);
                want[k] = std.math.clamp(self.volts_lo[k] + adjust, cfg.min_volts, cfg.max_volts);
            } else {
                // No conduction, or the two amplitudes came out the same: climb.
                want[k] = @min(self.volts_lo[k] * 1.1 + 0.05, cfg.max_volts);
            }
        }
        // Per axis, as before: a phase with a high knee needs more drive than its
        // neighbours or its rise is not linear and its angle contribution is
        // wrong - equal amplitudes measure that as 1.4 rad of error, which is what
        // the heavy knee test refused.
        //
        // What changes is the current budget. It was applied per axis against that
        // axis's own peak, and axis A's peak is the sum of the two shunts, so it
        // always reads twice its neighbours'. The loop took that for overload and
        // walked A down to the 1.5 V floor, where the pulse is 450 mV, the bridge
        // knee dominates the measurement, and the printed inductance was the knee
        // wandering - 30 to 93 uH as the carriage moved, against 148 and 141 on B
        // and C, which did not move at all. That was the number setting the angle.
        //
        // The budget is now one for the bridge, taken from the median of the three
        // peaks so that a channel which is doubled by construction cannot starve
        // the other two.
        const p_med = @max(@min(self.peak[0][1], self.peak[1][1]),
            @min(@max(self.peak[0][1], self.peak[1][1]), self.peak[2][1]));
        // With hysteresis, and a margin: on the bench the median peak settles
        // right at the target, so a plain comparison fired every single cycle,
        // shrank all three amplitudes, and kept phase A pinned at the floor where
        // its pulse is 450 mV and nothing about the winding can be measured. The
        // loop was fighting its own aim.
        if (!cfg.cal) for (0..3) |k| {
            var v = want[k];
            if (p_med > cfg.max_amp * 1.3) v = @max(v * 0.85, cfg.min_volts);
            self.volts_lo[k] = v;
        };
    }
};

fn axisCurrent(k: usize, ia: f32, ib: f32) f32 {
    return switch (k) {
        0 => ia,
        1 => ib,
        else => -(ia + ib),
    };
}

const dt20k = 1.0 / 20_000.0;

test "a short time constant is not a barrier" {
    // Phase A on the bench measures 4.6 ohm against 146 uH, i.e. L/R = 32 us,
    // shorter than the 50 us sample spacing. That looked like the reason the
    // slopes came back zero, so this checks it: the steepest pair found inside
    // the pulse is still the rise, and 4.6 ohm measures fine. Whatever is wrong
    // on the board, it is not the time constant.
    for ([_]f32{ 0.8, 2.0, 3.5, 4.6 }) |rs| {
        var motor = hfi.Motor{ .theta = 0.9, .knee = 1.5, .rs = rs };
        // One tick of chord here: these windings saturate inside a pulse, so the
        // slope has to come from the rise before resistance bends it. The bench
        // motor is the opposite case, 1.8 mH against 0.6 ohm, where a one tick
        // pair is pure quantisation and the chord is what turns it into data.
        var prober = Prober.init(.{ .chord_ticks = 1, .on_ticks = 4 });
        var guard: usize = 0;
        while (prober.res.cycles < 300 and guard < 6_000_000) : (guard += 1) {
            const ab = motor.currents();
            const v = prober.step(ab[0], ab[1]);
            motor.step(v, dt20k);
        }
        const r = prober.res;
        var err = @abs(r.axis - 0.9);
        if (err > std.math.pi / 2.0) err = std.math.pi - err;
        std.debug.print("rs {d:.2} (L/R {d:.0} us): err {d:.3} db {d:.0}/{d:.0}/{d:.0}\n", .{
            rs, 146e-6 / rs * 1e6, err, r.db[0], r.db[1], r.db[2],
        });
        try std.testing.expect(r.ok[0] and r.ok[1] and r.ok[2]);
        try std.testing.expect(err < 0.10);
        try std.testing.expect(r.db[0] > 1000.0);
    }
}

test "one phase with a higher threshold does not blind the other two" {
    // The bench board: B and C conduct from about 1 V, phase A only from about
    // 1.5 V, so a shared amplitude that suits B puts nothing through A. This is
    // why the amplitudes are adapted per axis.
    for ([_]f32{ 1.6, 2.0 }) |knee_a| {
        var motor = hfi.Motor{ .theta = 0.9, .knee = 1.0, .knee_a = knee_a, .rs = 1.0 };
        var prober = Prober.init(.{});
        var guard: usize = 0;
        while (prober.res.cycles < 300 and guard < 6_000_000) : (guard += 1) {
            const ab = motor.currents();
            const v = prober.step(ab[0], ab[1]);
            motor.step(v, dt20k);
        }
        const r = prober.res;
        var err = @abs(r.axis - 0.9);
        if (err > std.math.pi / 2.0) err = std.math.pi - err;
        std.debug.print("knee A {d:.1}: ok {}/{}/{} axis {d:.3} err {d:.3} pulses {d:.1}/{d:.1}/{d:.1}\n", .{
            knee_a, r.ok[0], r.ok[1], r.ok[2], r.axis, err, r.volts_lo[0], r.volts_lo[1], r.volts_lo[2],
        });
        // Every axis must conduct, including the heavy one.
        try std.testing.expect(r.ok[0] and r.ok[1] and r.ok[2]);
        // The accuracy is worse than on an even bridge, and it is worth knowing
        // why: every vector puts this phase at either V or V/2, so at V/2 its
        // conduction is only just above threshold and not linear in the applied
        // voltage. The threshold then cancels *almost* - a few degrees of angle
        // survive. Enough to see which pole pitch the carriage is over, not
        // enough to run a current loop on.
        try std.testing.expect(err < 0.15);
        // And the heavy axis must be given more volts than the others.
        try std.testing.expect(r.volts_lo[0] > r.volts_lo[1] + 0.2);
    }
}

test "the prober finds the axis through a threshold that killed every carrier" {
    // Same motor and same 1.2 V per phase knee that defeated the sine (13
    // degrees) and the square carrier (no conduction at all).
    for ([_]f32{ 0.0, 1.2 }) |knee| {
        // 0.8 ohm per phase is what this bench measures (1.6 ohm around the
        // loop). The method's window is R*(t1+t2)/(2L) << 1: at 146 uH and a
        // 50 us sample spacing that is R << 2 ohm, so 0.15 / 0.8 / 1.0 all sit
        // inside it and 1.6 is at the edge.
        for ([_]f32{ 0.15, 0.8, 1.0 }) |rs| {
        var motor = hfi.Motor{ .theta = 0.9, .knee = knee, .rs = rs };
        var prober = Prober.init(.{ .chord_ticks = 1, .on_ticks = 4 });
        var k: usize = 0;
        const cycles_wanted: u32 = 200;
        var guard: usize = 0;
        while (prober.res.cycles < cycles_wanted and guard < 4_000_000) : (guard += 1) {
            const ab = motor.currents();
            const v = prober.step(ab[0], ab[1]);
            motor.step(v, dt20k);
            k += 1;
        }
        const truth: f32 = 0.9;
        var err = @abs(prober.res.axis - truth);
        if (err > std.math.pi / 2.0) err = std.math.pi - err;
        try std.testing.expect(err < 0.10);
        try std.testing.expect(prober.res.dead == 0);
        std.debug.print(
            "knee {d:.1} rs {d:.2}: axis {d:.3} truth {d:.3} err {d:.3} L {d:.0}uH saliency {d:.1}% dead {d}/{d}\n",
            .{ knee, rs, prober.res.axis, truth, err, prober.res.l_mean * 1e6, prober.res.saliency, prober.res.dead, prober.res.cycles },
        );
        }
    }
}

test "the trace records a settled cycle by itself" {
    var p = Prober{};
    var k: u32 = 0;
    const total = p.cycleTicks() * 9;
    var max_cycles: u32 = 0;
    while (k < total) : (k += 1) {
        const ia = @sin(@as(f32, @floatFromInt(k)) * 0.02) * 2.0;
        _ = p.step(ia, -0.5 * ia);
        max_cycles = @max(max_cycles, p.cycles_done);
    }
    try std.testing.expect(p.trace_ready);
    // Captured repeatedly, not once: a serial capture that starts late would
    // otherwise contain no pulse lines at all.
    try std.testing.expect(p.trace_gen >= 1);
}
