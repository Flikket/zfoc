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

    /// The two amplitudes. Both have to conduct in all three phases, so each
    /// must be above twice the bridge knee, and each is limited by how much
    /// current the winding may see during one pulse.
    volts_lo: f32 = 3.2,
    volts_hi: f32 = 4.4,

    /// Ticks the pulse lasts. Three is the minimum for a slope: the current is
    /// sampled once per tick, and the first sample still sees the old voltage.
    on_ticks: u8 = 3,
    /// Reverse pulse, to bring the current back to zero.
    off_ticks: u8 = 3,
    /// Zero volts between sub cycles.
    gap_ticks: u8 = 3,
};

pub const Result = struct {
    /// 1/L along each phase axis, in 1/H.
    inv: [3]f32 = .{ 0.0, 0.0, 0.0 },
    /// Mean inductance seen along the three axes, in H.
    l_mean: f32 = 0.0,
    /// Modulation depth of 1/L with angle, in percent.
    saliency: f32 = 0.0,
    /// Rotor axis, folded into [0, pi) radians.
    axis: f32 = 0.0,
    /// Completed cycles.
    cycles: u32 = 0,
    /// Cycles in which at least one axis saw no conduction at both amplitudes:
    /// the pulses are too small for this bridge, raise `volts_lo`/`volts_hi`.
    dead: u32 = 0,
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

    /// Sum of sign corrected current steps, per (axis, amplitude).
    acc: [3][2]f32 = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } },
    have: [3][2]u32 = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } },
    /// Current along the active axis at the previous tick, for the slope.
    prev: f32 = 0.0,

    pub fn init(cfg: Config) Prober {
        return .{ .cfg = cfg };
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
            self.acc = .{ .{ 0.0, 0.0 }, .{ 0.0, 0.0 }, .{ 0.0, 0.0 } };
            self.have = .{ .{ 0, 0 }, .{ 0, 0 }, .{ 0, 0 } };
        }
        const s = t / sub;
        const w = t % sub;

        const axis: usize = s / 4;
        const rest = s % 4;
        const sign: f32 = if (rest / 2 == 0) 1.0 else -1.0;
        const amp: usize = rest % 2;
        const volts = if (amp == 0) cfg.volts_lo else cfg.volts_hi;

        // The phase axes are the phase currents themselves: the axis along
        // phase A is alpha, along B is ib, and along C is minus their sum.
        const c_now = axisCurrent(axis, ia, ib);

        // First sample of the pair, and the second one tick later.
        if (w + 1 == cfg.on_ticks - 1) {
            self.prev = c_now;
        } else if (w + 1 == cfg.on_ticks) {
            self.acc[axis][amp] += sign * (c_now - self.prev);
            self.have[axis][amp] += 1;
        }

        if (t + 1 == cycle) self.compute();

        self.tick +%= 1;

        if (w < cfg.on_ticks) return axisVolts(axis, sign * volts);
        if (w < cfg.on_ticks + cfg.off_ticks) return axisVolts(axis, -sign * volts);
        return vec3{ 0.0, 0.0, 0.0 };
    }

    fn compute(self: *Prober) void {
        const cfg = self.cfg;
        const dt = 1.0 / cfg.sample_hz;
        var inv = self.res.inv;
        var dead: u32 = 0;

        for (0..3) |k| {
            const n0 = self.have[k][0];
            const n1 = self.have[k][1];
            if (n0 == 0 or n1 == 0) {
                dead += 1;
                continue;
            }
            const f0: f32 = @floatFromInt(n0);
            const f1: f32 = @floatFromInt(n1);
            // Current step per tick, sign corrected so both polarities add up.
            const ds = (self.acc[k][1] / f1 - self.acc[k][0] / f0) / dt;
            if (@abs(ds) < 1.0e3) {
                // Less than 0.05 A per tick between 3.2 V and 4.4 V: nothing
                // conducted, so the pulse never beat the threshold.
                dead += 1;
                continue;
            }
            const l = (cfg.volts_hi - cfg.volts_lo) / ds;
            inv[k] = 1.0 / l;
        }

        const c = (inv[0] + inv[1] + inv[2]) / 3.0;
        const p = inv[0] - c;
        const q = (inv[2] - inv[1]) / @sqrt(3.0);
        var axis = 0.5 * std.math.atan2(q, p);
        if (axis < 0.0) axis += std.math.pi;
        const depth = @sqrt(p * p + q * q);

        self.res = .{
            .inv = inv,
            .l_mean = if (c > 0.0) 1.0 / c else 0.0,
            .saliency = if (c > 0.0) 100.0 * depth / c else 0.0,
            .axis = axis,
            .cycles = self.res.cycles + 1,
            .dead = self.res.dead + @as(u32, if (dead > 0) 1 else 0),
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

test "the prober finds the axis through a threshold that killed every carrier" {
    // Same motor and same 1.2 V per phase knee that defeated the sine (13
    // degrees) and the square carrier (no conduction at all).
    for ([_]f32{ 0.0, 1.2 }) |knee| {
        var motor = hfi.Motor{ .theta = 0.9, .knee = knee };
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
        std.debug.print(
            "knee {d:.1}: axis {d:.3} truth {d:.3} err {d:.3} L {d:.0}uH saliency {d:.1}% dead {d}/{d}\n",
            .{ knee, prober.res.axis, truth, err, prober.res.l_mean * 1e6, prober.res.saliency, prober.res.dead, prober.res.cycles },
        );
        try std.testing.expect(err < 0.05);
        try std.testing.expect(prober.res.saliency > 10.0);
    }
}
