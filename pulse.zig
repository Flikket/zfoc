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
    sample_hz: f32 = 20_000.0,

    /// Base amplitude of the small pulse, adapted every cycle so that the peak
    /// current lands near `target_amp`. The large one is `hi_ratio` times it.
    ///
    /// It has to be adapted rather than fixed because the knee is not known to
    /// a factor of two: at 1.2 V of knee, 3.6 V leaves 2.4 V across the winding
    /// and the current is right; at 2.3 V of knee the same 3.6 V leaves nothing
    /// and the pulses stop conducting, while raising it blindly would put five
    /// amps through a winding that only wanted two.
    volts_lo: f32 = 3.6,
    hi_ratio: f32 = 1.3,
    /// Effective voltage to aim for during the *small* pulse, i.e. what is left
    /// after the knee. Adapting on the current instead would not work: with a
    /// low resistance the current target is reached just below the knee, and the
    /// small pulse oscillates on the edge of not conducting.
    eff_lo_volts: f32 = 1.0,
    /// Current above which the amplitudes are pulled back regardless.
    max_amp: f32 = 2.6,
    /// Hard ceiling on the low amplitude, whatever the adaptation wants.
    max_volts: f32 = 5.5,

    /// Ticks a pulse lasts. The slope is taken from pairs of samples inside it,
    /// and there must be more than one pair: the slope falls as the current
    /// grows, because of the winding resistance, and fitting a line through
    /// those pairs removes R without knowing it.
    on_ticks: u8 = 4,
    /// Reverse pulse, to bring the current back to zero.
    off_ticks: u8 = 4,
    /// Zero volts between sub cycles. This is not decoration: with a winding
    /// resistance the reverse pulse is steeper than the forward one, so a pair
    /// of equal pulses does not quite return the current to zero, and the error
    /// accumulates over the twelve sub cycles of a measurement. The gap lets it
    /// decay to nothing (L/R here is about 1.3 ms) so every pulse starts from
    /// the same place.
    gap_ticks: u8 = 18,
};

pub const Result = struct {
    /// 1/L along each phase axis, in 1/H.
    inv: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// True if that axis produced a usable fit in the last cycle.
    ok: [3]bool = .{ false, false, false },
    /// Amplitudes in use for that cycle.
    volts_lo: f32 = 0.0,
    volts_hi: f32 = 0.0,
    /// Mean inductance seen along the three axes, in H.
    l_mean: f32 = 0.0,
    /// Modulation depth of 1/L with angle, in percent.
    saliency: f32 = 0.0,
    /// Rotor axis, folded into [0, pi) radians.
    axis: f32 = 0.0,
    /// Completed cycles.
    cycles: u32 = 0,
    /// Largest current seen during the cycle that produced this result.
    peak_amp: f32 = 0.0,
    /// Cycles in which at least one axis saw no conduction at both amplitudes:
    /// the pulses are too small for this bridge, raise `volts_lo`/`volts_hi`.
    dead: u32 = 0,
};

/// Least squares line y = b + m*x, accumulated incrementally.
///
/// x is the current, y the slope of the current. Both are multiplied by the
/// pulse polarity first, so a rising +V pulse and a falling -V pulse lie on the
/// same line:
///
///     slope = (v_eff - R*i) / L
///
/// The intercept is v_eff/L - the value with the winding resistance removed -
/// and the fitted slope is -R/L, which is how R shows up without being known.
const Fit = struct {
    n: u32 = 0,
    sx: f32 = 0.0,
    sy: f32 = 0.0,
    sxx: f32 = 0.0,
    sxy: f32 = 0.0,

    fn add(self: *Fit, x: f32, y: f32) void {
        self.n += 1;
        self.sx += x;
        self.sy += y;
        self.sxx += x * x;
        self.sxy += x * y;
    }

    fn intercept(self: Fit) ?f32 {
        if (self.n < 3) return null;
        const n: f32 = @floatFromInt(self.n);
        const den = n * self.sxx - self.sx * self.sx;
        if (@abs(den) < 1e-9) return null;
        return (self.sy * self.sxx - self.sx * self.sxy) / den;
    }
};

/// Voltage vector along phase `k`, of amplitude `v` (line to neutral).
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

    /// Slope versus current, per (axis, amplitude).
    acc: [3][2]Fit = .{ .{ .{}, .{} }, .{ .{}, .{} }, .{ .{}, .{} } },
    /// Current along the active axis at the previous tick, for the slope.
    prev: f32 = 0.0,
    prev_ok: bool = false,
    /// Largest current magnitude seen since the last measurement cycle, per
    /// amplitude (0 = small, 1 = large).
    peak: [2]f32 = .{ 0.0, 0.0 },
    /// Amplitudes in use, adapted between cycles.
    volts_lo: f32 = 0.0,
    volts_hi: f32 = 0.0,

    pub fn init(cfg: Config) Prober {
        return .{
            .cfg = cfg,
            .volts_lo = cfg.volts_lo,
            .volts_hi = cfg.volts_lo * cfg.hi_ratio,
        };
    }

    pub fn voltsLo(self: *const Prober) f32 {
        return self.volts_lo;
    }

    pub fn voltsHi(self: *const Prober) f32 {
        return self.volts_hi;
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
    pub fn step(self: *Prober, ia: f32, ib: f32) vec3 {
        const cfg = self.cfg;
        const sub = self.subTicks();
        const cycle = 12 * sub;
        const t = self.tick % cycle;
        if (t == 0) {
            self.acc = .{ .{ .{}, .{} }, .{ .{}, .{} }, .{ .{}, .{} } };
            self.peak = .{ 0.0, 0.0 };
        }
        const s = t / sub;
        const w = t % sub;

        const axis: usize = s / 4;
        const rest = s % 4;
        const sign: f32 = if (rest / 2 == 0) 1.0 else -1.0;
        const amp: usize = rest % 2;
        const volts = if (amp == 0) self.volts_lo else self.volts_hi;

        // The phase axes are the phase currents themselves: the axis along
        // phase A is alpha, along B is ib, and along C is minus their sum.
        const c_now = axisCurrent(axis, ia, ib);

        const in_on = w < cfg.on_ticks;
        const in_off = w >= cfg.on_ticks and w < cfg.on_ticks + cfg.off_ticks;
        if (in_on or in_off) self.peak[amp] = @max(self.peak[amp], @abs(c_now));
        // Polarity of the voltage actually applied this tick: `sign` during the
        // pulse, its opposite during the reverse pulse. Getting this wrong only
        // shows up on the negative sub cycles, where it silently mixes two
        // lines of opposite slope into one fit.
        const pol: f32 = if (in_on) sign else -sign;

        // Slope against current, from pairs of samples inside one pulse. Pairs
        // that straddle a voltage change would mix two different v_eff.
        if ((in_on or in_off) and self.prev_ok) {
            const dt = 1.0 / cfg.sample_hz;
            const slope = (c_now - self.prev) / dt;
            const mid = 0.5 * (c_now + self.prev);

            self.acc[axis][amp].add(pol * mid, pol * slope);
        }
        self.prev = c_now;
        // A pair must not straddle a voltage change: the sample at the first
        // tick of a phase still carries the previous one, and the sample at the
        // last tick of a phase is the last one the next phase inherits.
        self.prev_ok = (in_on and w > 0 and w + 1 < cfg.on_ticks) or
            (in_off and w > cfg.on_ticks and w + 1 < cfg.on_ticks + cfg.off_ticks);

        if (t + 1 == cycle) self.compute();

        self.tick +%= 1;

        if (in_on) return axisVolts(axis, sign * volts);
        if (in_off) return axisVolts(axis, -sign * volts);
        return vec3{ 0.0, 0.0, 0.0 };
    }

    fn compute(self: *Prober) void {
        var inv = self.res.inv;
        var ok = self.res.ok;
        var dead: u32 = 0;
        // Mean of intercept_lo / intercept_hi over the axes whose pulses both
        // conducted: it is eff_lo/(eff_lo + dV) and needs no knowledge of L.
        var r_worst: f32 = 1.0;

        for (0..3) |k| {
            // Intercept of slope against current, per amplitude: v_eff/L with
            // the winding resistance fitted out.
            const b_lo = self.acc[k][0].intercept();

            const b_hi = self.acc[k][1].intercept();
            if (b_lo == null or b_hi == null) {
                // Fewer than three samples, i.e. one of the two pulses did not
                // conduct. Say so instead of quietly averaging nothing.
                ok[k] = false;
                dead += 1;
                continue;
            }
            const db = b_hi.? - b_lo.?;
            if (@abs(db) < 1.0e3) {
                // Less than 0.05 A per tick between the two amplitudes: nothing
                // conducted, so the pulses never beat the threshold.
                ok[k] = false;
                dead += 1;
                continue;
            }
            const l = (self.volts_hi - self.volts_lo) / db;
            inv[k] = 1.0 / l;
            ok[k] = true;
            if (b_hi.? > 1e-3) {
                // The axis with the smallest ratio is the one whose pulse is
                // closest to the threshold. Adapting on the mean lets that axis
                // starve while the other two are comfortable, which is exactly
                // what a bridge with one high threshold phase does.
                r_worst = @min(r_worst, b_lo.? / b_hi.?);
            }
        }

        const c = (inv[0] + inv[1] + inv[2]) / 3.0;
        const p = inv[0] - c;
        const q = (inv[2] - inv[1]) / @sqrt(3.0);
        var axis = 0.5 * std.math.atan2(q, p);
        if (axis < 0.0) axis += std.math.pi;
        const depth = @sqrt(p * p + q * q);

        self.res = .{
            .inv = inv,
            .ok = ok,
            .volts_lo = self.volts_lo,
            .volts_hi = self.volts_hi,
            .l_mean = if (c > 0.0) 1.0 / c else 0.0,
            .saliency = if (c > 0.0) 100.0 * depth / c else 0.0,
            .axis = axis,
            .cycles = self.res.cycles + 1,
            .dead = self.res.dead + @as(u32, if (dead > 0) 1 else 0),
            .peak_amp = self.peak[0],
        };

        // Adapt the amplitudes for the next cycle. The knee eats part of the
        // pulse and the winding resistance the rest, and neither is known to a
        // factor of two, so aim at a current instead of at a voltage.
        const cfg = self.cfg;
        const dv = self.volts_hi - self.volts_lo;
        if (r_worst < 0.95) {
            const r = r_worst;
            const eff_lo = dv * r / (1.0 - r);
            const adjust = std.math.clamp(cfg.eff_lo_volts - eff_lo, -0.4, 0.4);
            self.volts_lo = std.math.clamp(self.volts_lo + adjust, 1.5, cfg.max_volts);
        } else {
            // Nothing conducted, or the two amplitudes came out the same: climb.
            self.volts_lo = @min(self.volts_lo * 1.1 + 0.05, cfg.max_volts);
        }
        if (self.peak[1] > cfg.max_amp) self.volts_lo = @max(self.volts_lo * 0.9, 1.5);
        self.volts_hi = self.volts_lo * cfg.hi_ratio;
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

test "the prober finds the axis through a threshold that killed every carrier" {
    // Same motor and same 1.2 V per phase knee that defeated the sine (13
    // degrees) and the square carrier (no conduction at all).
    for ([_]f32{ 0.0, 1.2 }) |knee| {
        for ([_]f32{ 0.15, 1.0, 1.6 }) |rs| {
        var motor = hfi.Motor{ .theta = 0.9, .knee = knee, .rs = rs };
        var prober = Prober.init(.{});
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
