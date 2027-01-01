//! Sliding mode observer (SMO) with a phase locked loop (PLL): rotor angle and
//! speed from the back-EMF of the motor. No saliency, no sensor.
//!
//! Pure math, no hardware access. `zig build test` runs it against the simulated
//! motor of hfi.zig.
//!
//! # Why not HFI
//!
//! HFI reads the rotor position out of the inductance, which needs the
//! inductance to depend on the angle (saliency). This motor is coreless: three
//! coils in a printed carriage over a magnet track, no iron in the windows. Each
//! phase measures 29 to 35 uH and the value does not move with position, so
//! there is no signal for HFI to demodulate. What does depend on position is the
//! back-EMF,
//!
//!     e_ab = w * lambda * (-sin th, cos th)     (alpha-beta, stationary)
//!
//! and that is what this module reads.
//!
//! # Observer
//!
//! Plant, alpha-beta:   L di/dt = v - R i - e
//!
//! Observer: the same plant with the unknown e replaced by a switching term,
//!
//!     i_hat' = a * i_hat + b * (v - z),    z = k * sat((i_hat - i) / phi)
//!
//! with the exact discretisation of the plant over one sample,
//!
//!     a = exp(-R dt / L),    b = (1 - a) / R.
//!
//! An Euler step is not usable: R dt / L is 1.6 at 20 kHz with 32 uH.
//!
//! The error obeys ie' = a * ie - b * (z - e). In steady state its mean gives
//!
//!     mean(z) = e - R * ie     =>     e = mean(z) + R * ie.
//!
//! That is the back-EMF estimate the module uses, and the term R * ie is not a
//! refinement. In discrete time the error does not go to zero: it settles at
//! e / R, so z alone under-reads the back-EMF. The estimate is the low pass of
//! z + R * ie.
//!
//! The discrete error only stays inside the boundary layer when the observer
//! gain k / phi is below (1 + a) * R / (1 - a), about 1.5 V/A for R = 1 ohm and
//! this sample rate. The defaults sit in that linear band (k / phi = 1 V/A),
//! where the observer is a Luenberger observer with a saturation as a safety
//! net. The sliding gain k must exceed the back-EMF amplitude plus the bridge
//! voltage error, or the saturation clips the estimate.
//!
//! # Bridge dead zone
//!
//! Each phase conducts only above a threshold (the knee, 1.0 to 1.5 V on this
//! bridge). The commanded phase voltage is therefore not the applied one. A
//! knee of 1.2 V is a voltage error that looks exactly like back-EMF to the
//! observer, so the observer models the dead zone explicitly (`bridgeVolts`).
//!
//! # Angle and speed (PLL)
//!
//! The phase detector projects the estimated back-EMF on the estimated d axis,
//! with the sign of the estimated speed, because the back-EMF vector sits 90
//! degrees ahead of the rotor for a positive speed and 90 degrees behind it for
//! a negative one:
//!
//!     d = e_a cos(th_hat) + e_b sin(th_hat)
//!     eps = -sign(w_hat) * d / |e|  ~  th - th_hat
//!
//! Without the sign, a rotor turning backwards locks with an error of pi: the
//! speed is right and the angle is wrong. The detector is bounded, and it does
//! not need an arctangent in the interrupt. The type 2 loop is
//!
//!     w_hat = kp * eps + integral,   integral += ki * eps * dt,   th_hat += w_hat * dt
//!
//! with kp = 2 zeta wn and ki = wn^2 from the bandwidth and damping. Pull-in
//! works from within plus or minus 90 degrees of the true angle; a larger start
//! error is the job of the open loop start, not of this loop.
//!
//! The low pass on e_hat delays the back-EMF vector by atan(w / wc), where
//! wc = 2 pi f_cut and w is signed. At 40 Hz with a 300 Hz cut-off that is 7.6
//! degrees, which the loop would otherwise take as the rotor position. The
//! detector adds the delay back (`lag_comp`).
//!
//! # Limits
//!
//! The back-EMF is proportional to speed. Below `min_emf_volts` there is no
//! angle: the observer reports `valid = false`, holds the angle and clears the
//! integrator. A standing start needs an open loop ramp, which the firmware
//! does not have yet. A carriage moved by hand gives a usable back-EMF, and that
//! is the first check on the bench.
//!
//! The angle is the rotor angle in the frame of the applied voltages. Its offset
//! against the magnet track is fixed by the motor and is not measured here.

const std = @import("std");
const hfi = @import("hfi.zig");

pub const vec2 = hfi.vec2;
pub const vec3 = hfi.vec3;

/// Alpha-beta of three phase quantities. Valid with or without a common mode:
/// the star point of the motor floats, so a common mode is not a current or a
/// winding voltage. With a zero sum it is the usual Clarke transform, and for
/// the currents (ia, ib, -(ia+ib)) it is exactly `hfi.clarkeAB`.
pub fn alphaBeta(abc: vec3) vec2 {
    const a, const b, const c = abc;
    return .{ a - (a + b + c) / 3.0, (b - c) / @sqrt(3.0) };
}

/// Voltage a phase actually applies for a commanded voltage `v`, with a
/// conduction threshold `knee`: nothing conducts inside +-knee and the rest of
/// the command is applied.
pub fn bridgeVolts(v: vec3, knee: f32) vec3 {
    if (knee <= 0.0) return v;
    var out: vec3 = undefined;
    inline for (0..3) |k| {
        const x = v[k];
        const mag = @max(@abs(x) - knee, 0.0);
        out[k] = if (x >= 0.0) mag else -mag;
    }
    return out;
}

/// The voltage the bridge applies, from the duties the timer was given. A duty
/// of 1 is the top rail and 0 the bottom, so the voltage to the bus midpoint is
/// (d - 1/2) * vdc. The duty already contains the common mode and any clamping,
/// which is why this, and not the voltage that was asked for, is the input of
/// the observer.
pub fn appliedVolts(duties: vec3, vdc: f32, knee: f32) vec2 {
    const phase = (duties - @as(vec3, @splat(0.5))) * @as(vec3, @splat(vdc));
    return alphaBeta(bridgeVolts(phase, knee));
}

/// Causal median of the last five samples of one channel. On the bench, phase B
/// jumps by about 2.2 A for one or two samples at a time, and the jumps come in
/// pairs (up, then back down). A median of three removes a lone sample but lets
/// a two-sample event through: the window showed 227-231 mV back-EMF peaks with
/// 2-4 jumps each. A median of five removes both. The price is a delay of two
/// samples (50 us at 40 kHz).
pub const Median5 = struct {
    x1: f32 = 0.0,
    x2: f32 = 0.0,
    x3: f32 = 0.0,
    x4: f32 = 0.0,

    pub fn push(self: *Median5, x: f32) f32 {
        var a = [5]f32{ x, self.x1, self.x2, self.x3, self.x4 };
        // insertion sort, five elements
        var i: usize = 1;
        while (i < 5) : (i += 1) {
            const v = a[i];
            var j = i;
            while (j > 0 and a[j - 1] > v) : (j -= 1) a[j] = a[j - 1];
            a[j] = v;
        }
        self.x4 = self.x3;
        self.x3 = self.x2;
        self.x2 = self.x1;
        self.x1 = x;
        return a[2];
    }
};

test "median of five removes one- and two-sample spikes, delays a step by two samples" {
    // steady 0.5 A with a one-sample and a two-sample 2.7 A event
    const seq = [_]f32{ 0.5, 0.5, 0.5, 2.7, 0.5, 0.5, 0.5, 2.7, 2.7, 0.5, 0.5, 0.5, 0.5, 0.5 };
    var f = Median5{};
    for (seq, 0..) |x, k| {
        const y = f.push(x);
        if (k >= 4) try std.testing.expectApproxEqAbs(@as(f32, 0.5), y, 1e-6);
    }

    // a step from 0 to 1 A comes through two samples late
    var g = Median5{};
    try std.testing.expectEqual(@as(f32, 0.0), g.push(0.0));
    try std.testing.expectEqual(@as(f32, 0.0), g.push(0.0));
    try std.testing.expectEqual(@as(f32, 0.0), g.push(0.0));
    try std.testing.expectEqual(@as(f32, 0.0), g.push(1.0));
    try std.testing.expectEqual(@as(f32, 0.0), g.push(1.0));
    try std.testing.expectEqual(@as(f32, 1.0), g.push(1.0));
}

pub const Config = struct {
    /// Rate at which `step` is called (the PWM / current sampling rate).
    sample_hz: f32 = 20_000.0,

    /// Nominal phase resistance [ohm] and inductance [H] of the model. The
    /// measured coreless windings are about 30 uH and 0.7 to 1.3 ohm.
    r_ohm: f32 = 0.1,
    l_henry: f32 = 32e-6,

    /// Sliding gain [V]. It must exceed the back-EMF amplitude plus the bridge
    /// voltage error, or the saturation clips the estimate. The firmware reports
    /// the back-EMF at speed, which is the number to size this against.
    k_volts: f32 = 2.5,

    /// Width of the boundary layer [A] around the sliding surface. Inside it the
    /// observer is linear with gain k / phi, and that gain sets the discrete
    /// stability limit (see the header). It must not be zero.
    phi_amps: f32 = 2.5,

    /// Cut-off of the low pass on the back-EMF estimate [Hz]. Well below the PWM
    /// frequency, which attenuates the switching ripple by about fpwm / fcut,
    /// and well above the electrical frequency of the motor.
    emf_cut_hz: f32 = 500.0,

    /// PLL bandwidth [Hz] and damping. Set the bandwidth against the speed of the
    /// carriage; damping 0.707 is a good default.
    pll_bw_hz: f32 = 30.0,
    pll_zeta: f32 = 0.707,

    /// Back-EMF amplitude [V] below which the angle is not trusted.
    min_emf_volts: f32 = 0.05,

    /// Clamp of the electrical speed estimate [rad/s].
    max_omega: f32 = hfi.tau * 500.0,

    /// Add the phase delay of the back-EMF filter back into the detector.
    lag_comp: bool = true,
};

pub const Observer = struct {
    cfg: Config,

    /// Discrete model: i_hat' = a * i_hat + b * (v - z).
    a: f32,
    b: f32,
    /// Low pass coefficient of the back-EMF estimate, and its cut-off in rad/s
    /// for the delay compensation.
    lpf: f32,
    wc: f32,
    /// PLL gains.
    kp: f32,
    ki: f32,

    /// Estimated stationary-frame current [A].
    i_hat: vec2 = .{ 0.0, 0.0 },
    /// Estimated back-EMF [V].
    e_hat: vec2 = .{ 0.0, 0.0 },
    /// Estimated electrical angle [rad], in [0, tau).
    theta: f32 = 0.0,
    /// Estimated electrical speed [rad/s], signed.
    omega: f32 = 0.0,
    /// Integrator of the PLL [rad/s].
    integral: f32 = 0.0,
    /// Back-EMF amplitude |e_hat| [V].
    emf: f32 = 0.0,
    /// Phase error fed to the PLL [rad, bounded to [-1, 1]].
    err: f32 = 0.0,
    /// True when the back-EMF is above `min_emf_volts`, so theta is tracked.
    valid: bool = false,
    /// Last current error i_hat - i_measured [A], and the last injection z [V].
    /// Published as window means: a steady non-zero ie is the sign that the
    /// model does not follow the measured current.
    ie: vec2 = .{ 0.0, 0.0 },
    z: vec2 = .{ 0.0, 0.0 },

    pub fn init(cfg: Config) Observer {
        const dt = 1.0 / cfg.sample_hz;
        const a = @exp(-cfg.r_ohm * dt / cfg.l_henry);
        const b = if (cfg.r_ohm > 0.0) (1.0 - a) / cfg.r_ohm else dt / cfg.l_henry;
        const wn = hfi.tau * cfg.pll_bw_hz;
        return .{
            .cfg = cfg,
            .a = a,
            .b = b,
            .lpf = 1.0 - @exp(-hfi.tau * cfg.emf_cut_hz / cfg.sample_hz),
            .wc = hfi.tau * cfg.emf_cut_hz,
            .kp = 2.0 * cfg.pll_zeta * wn,
            .ki = wn * wn,
        };
    }

    /// Estimated angle in [0, tau).
    pub fn angle(self: *const Observer) f32 {
        return self.theta;
    }

    pub fn angleDeg(self: *const Observer) f32 {
        return self.theta * 180.0 / std.math.pi;
    }

    /// One control step. `i_ab` is the measured stationary-frame current [A] and
    /// `v_ab` the voltage the bridge applies for this sample [V], after the dead
    /// zone (see `appliedVolts`).
    pub fn step(self: *Observer, i_ab: vec2, v_ab: vec2) void {
        const cfg = self.cfg;
        const dt = 1.0 / cfg.sample_hz;

        // 1) switching term from the error between model and measurement
        const ie = self.i_hat - i_ab;
        const z = vec2{
            cfg.k_volts * sat1(ie[0], cfg.phi_amps),
            cfg.k_volts * sat1(ie[1], cfg.phi_amps),
        };

        // 2) back-EMF estimate: e = mean(z) + R * ie (see the header)
        self.ie = ie;
        self.z = z;
        const raw = z + @as(vec2, @splat(cfg.r_ohm)) * ie;
        self.e_hat += @as(vec2, @splat(self.lpf)) * (raw - self.e_hat);

        // 3) model current for the next sample
        self.i_hat = @as(vec2, @splat(self.a)) * self.i_hat +
            @as(vec2, @splat(self.b)) * (v_ab - z);

        // 4) PLL on the back-EMF angle
        const e = self.e_hat;
        self.emf = @sqrt(e[0] * e[0] + e[1] * e[1]);
        if (self.emf < cfg.min_emf_volts) {
            // No usable back-EMF: hold the angle and clear the integrator, so a
            // burst of noise cannot wind it up and send the estimate off. This
            // is the lesson of hfi.zig, where a wound integrator crept on with
            // no carrier at all.
            self.valid = false;
            self.err = 0.0;
            self.integral = 0.0;
            self.omega = 0.0;
            return;
        }
        self.valid = true;

        const s = hfi.sinCos(self.theta);
        // projection on the estimated d axis. The back-EMF vector points 90
        // degrees ahead of the rotor for a positive speed and 90 degrees behind
        // it for a negative one, so the sign of the speed goes into the detector.
        // The sign of the quadrature axis would also do on the right lock, but
        // it has a stable false lock at theta + pi for a backwards rotor.
        const d = e[0] * s.c + e[1] * s.s;
        const sgn: f32 = if (self.omega >= 0.0) 1.0 else -1.0;
        var eps = -sgn * d / self.emf;
        // The filter delays the measured vector by atan(w / wc) (signed w): the
        // detector adds the same amount back, so the loop locks on the true angle.
        if (cfg.lag_comp) eps += std.math.atan(self.omega / self.wc);
        eps = std.math.clamp(eps, -1.0, 1.0);
        self.err = eps;

        const max = cfg.max_omega;
        self.integral = std.math.clamp(self.integral + self.ki * eps * dt, -max, max);
        self.omega = std.math.clamp(self.kp * eps + self.integral, -max, max);
        self.theta = hfi.wrapTau(self.theta + self.omega * dt);
    }
};

/// Saturation, linear within +-phi and +-1 outside it.
fn sat1(x: f32, phi: f32) f32 {
    return std.math.clamp(x / phi, -1.0, 1.0);
}

// ---------------------------------------------------------------------------
// Tests: the observer against the simulated motor of hfi.zig.
// ---------------------------------------------------------------------------

const Motor = hfi.Motor;

/// A coreless motor for the model: L equal on d and q, R of 1 ohm, back-EMF
/// amplitude `emf_volts` at electrical speed `omega`.
fn coreless(theta: f32, omega: f32, emf_volts: f32) Motor {
    return .{
        .ld = 32e-6,
        .lq = 32e-6,
        .rs = 0.1,
        .flux = if (omega != 0.0) emf_volts / @abs(omega) else 0.0,
        .theta = hfi.wrapTau(theta),
        .omega = omega,
    };
}

const Run = struct {
    max_err: f32,
    rms_err: f32,
    mean_omega: f32,
    valid_at_end: bool,
};

/// Drive with an open loop voltage vector of `amp` volts at `drive_w` rad/s.
/// The rotor does not have to be synchronous with it: the observer only sees
/// the voltage it was given. `knee` is the bridge threshold of the motor, and
/// the observer models the same threshold. Settle for `settle` samples, then
/// measure for `measure`.
///
/// The voltage is applied as the bridge does it: commanded, cut by the dead
/// zone per phase, and then the floating star point takes the mean. The motor
/// model is stepped ten times per observer sample, because the single Euler
/// step of hfi.zig is not accurate at R dt / L = 1.6.
fn run(obs: *Observer, motor: *Motor, amp: f32, drive_w: f32, knee: f32, settle: usize, measure: usize) Run {
    const dt = 1.0 / obs.cfg.sample_hz;
    const sub = 10;
    const sub_dt = dt / @as(f32, sub);
    var t: f32 = 0.0;
    var max_err: f32 = 0.0;
    var sum_sq: f32 = 0.0;
    var sum_w: f32 = 0.0;

    for (0..settle + measure) |n| {
        const i = motor.currents();
        const v_cmd = hfi.inv_clarke(.{ amp * @cos(drive_w * t), amp * @sin(drive_w * t) });
        const v_bridge = bridgeVolts(v_cmd, knee);
        const mean = (v_bridge[0] + v_bridge[1] + v_bridge[2]) / 3.0;
        const v_phys = v_bridge - @as(vec3, @splat(mean));
        obs.step(hfi.clarkeAB(i), alphaBeta(v_phys));

        for (0..sub) |_| motor.step(v_phys, sub_dt);
        t += dt;

        if (n >= settle) {
            const e = @abs(hfi.wrapPi(obs.theta - motor.theta));
            max_err = @max(max_err, e);
            sum_sq += e * e;
            sum_w += obs.omega;
        }
    }
    const n: f32 = @floatFromInt(measure);
    return .{
        .max_err = max_err,
        .rms_err = @sqrt(sum_sq / n),
        .mean_omega = sum_w / n,
        .valid_at_end = obs.valid,
    };
}

test "tracks a spinning rotor forwards" {
    // 200 rad/s (about 32 Hz) with 1 V of back-EMF.
    var motor = coreless(0.3, 200.0, 1.0);
    var obs = Observer.init(.{});
    const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 5_000, 5_000);
    try std.testing.expect(s.valid_at_end);
    try std.testing.expect(s.max_err < 0.02); // about 1 degree
    try std.testing.expect(@abs(s.mean_omega - 200.0) < 4.0);
}

test "tracks a rotor spinning backwards, without a pi error" {
    var motor = coreless(2.0, -200.0, 1.0);
    var obs = Observer.init(.{});
    const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 5_000, 5_000);
    try std.testing.expect(s.max_err < 0.02);
    try std.testing.expect(@abs(s.mean_omega + 200.0) < 4.0);
}

test "pulls in from a start error inside 90 degrees" {
    var motor = coreless(2.5, 200.0, 1.0);
    var obs = Observer.init(.{});
    obs.theta = 2.5 - 1.2;
    const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 6_000, 2_000);
    try std.testing.expect(s.max_err < 0.035); // 2 degrees
}

test "no back-EMF, no angle: the estimate holds and does not creep" {
    // Standstill: the carriage does not move, so there is nothing to see.
    var motor = coreless(1.0, 0.0, 0.0);
    var obs = Observer.init(.{});
    const held = obs.theta;
    const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 50.0, 0.0, 4_000, 4_000);
    try std.testing.expect(!s.valid_at_end);
    try std.testing.expectEqual(held, obs.theta);
    try std.testing.expectEqual(@as(f32, 0.0), obs.integral);
    try std.testing.expectEqual(@as(f32, 0.0), obs.omega);
}

test "a wound up integrator is cleared when the back-EMF disappears" {
    var obs = Observer.init(.{ .sample_hz = 20_000.0 });
    obs.integral = 3.0;
    obs.omega = 3.0;
    const held = obs.theta;
    var i: u32 = 0;
    while (i < 4_000) : (i += 1) obs.step(.{ 0.0, 0.0 }, .{ 0.0, 0.0 });
    try std.testing.expectEqual(@as(f32, 0.0), obs.integral);
    try std.testing.expectEqual(@as(f32, 0.0), obs.omega);
    try std.testing.expectEqual(held, obs.theta);
    try std.testing.expect(!obs.valid);
}

test "the filter delay is compensated: without it the angle reads late" {
    // With a 300 Hz filter at 40 Hz electrical the delay is 7.6 degrees.
    const cfg = Config{ .emf_cut_hz = 300.0 };
    {
        var motor = coreless(0.9, 250.0, 1.0);
        var obs = Observer.init(cfg);
        const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 6_000, 4_000);
        try std.testing.expect(s.max_err < 0.02);
    }
    {
        var motor = coreless(0.9, 250.0, 1.0);
        var c = cfg;
        c.lag_comp = false;
        var obs = Observer.init(c);
        const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 6_000, 4_000);
        try std.testing.expect(s.rms_err > 0.07); // about 4 degrees or more
    }
}

test "a bridge knee is modelled and then does not move the angle" {
    // 1.2 V per phase, as measured on the bench, and a 3 V drive so that the
    // phases swing through the threshold.
    {
        var motor = coreless(0.9, 200.0, 1.0);
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 3.0, 2.0 * std.math.pi * 30.0, 1.2, 6_000, 4_000);
        try std.testing.expect(s.max_err < 0.06); // about 3 degrees
        try std.testing.expect(@abs(obs.emf - 1.0) < 0.1);
    }
    // Control: the same knee, left out of the model. The threshold then reads as
    // back-EMF and the angle is wrong.
    {
        var motor = coreless(0.9, 200.0, 1.0);
        var obs = Observer.init(.{});
        const s = runNoModel(&obs, &motor, 3.0, 2.0 * std.math.pi * 30.0, 1.2, 6_000, 4_000);
        try std.testing.expect(s.max_err > 0.1);
    }
}

/// `run`, but the observer is told the voltage was applied without the dead
/// zone. This is the control case for the test above.
fn runNoModel(obs: *Observer, motor: *Motor, amp: f32, drive_w: f32, knee: f32, settle: usize, measure: usize) Run {
    const dt = 1.0 / obs.cfg.sample_hz;
    const sub = 10;
    const sub_dt = dt / @as(f32, sub);
    var t: f32 = 0.0;
    var max_err: f32 = 0.0;
    var sum_sq: f32 = 0.0;
    var sum_w: f32 = 0.0;
    for (0..settle + measure) |n| {
        const i = motor.currents();
        const v_cmd = hfi.inv_clarke(.{ amp * @cos(drive_w * t), amp * @sin(drive_w * t) });
        const v_bridge = bridgeVolts(v_cmd, knee);
        const mean = (v_bridge[0] + v_bridge[1] + v_bridge[2]) / 3.0;
        const v_phys = v_bridge - @as(vec3, @splat(mean));
        obs.step(hfi.clarkeAB(i), alphaBeta(v_cmd));
        for (0..sub) |_| motor.step(v_phys, sub_dt);
        t += dt;
        if (n >= settle) {
            const e = @abs(hfi.wrapPi(obs.theta - motor.theta));
            max_err = @max(max_err, e);
            sum_sq += e * e;
            sum_w += obs.omega;
        }
    }
    const n: f32 = @floatFromInt(measure);
    return .{ .max_err = max_err, .rms_err = @sqrt(sum_sq / n), .mean_omega = sum_w / n, .valid_at_end = obs.valid };
}

test "measurement noise does not unlock the loop" {
    // A tenth of the boundary layer: the PWM residue on the bench is of this order.
    var motor = coreless(1.3, 200.0, 1.0);
    motor.noise = 0.05;
    var obs = Observer.init(.{});
    const s = run(&obs, &motor, 2.0, 2.0 * std.math.pi * 30.0, 0.0, 6_000, 4_000);
    try std.testing.expect(s.valid_at_end);
    try std.testing.expect(s.rms_err < 0.05);
}

test "the bridge dead zone cuts the commanded voltage by the threshold" {
    const v = bridgeVolts(.{ 3.0, -3.0, 0.5 }, 1.2);
    try std.testing.expectApproxEqAbs(1.8, v[0], 1e-6);
    try std.testing.expectApproxEqAbs(-1.8, v[1], 1e-6);
    try std.testing.expectApproxEqAbs(0.0, v[2], 1e-6); // inside the threshold: nothing conducts
    const same = bridgeVolts(.{ 3.0, -3.0, 0.5 }, 0.0);
    try std.testing.expectEqual(@as(f32, 0.5), same[2]);
}

test "applied volts from duties: common mode and clamping" {
    const vdc: f32 = 20.0;
    // A 5 V vector on the centred modulation: the common mode the svpwm adds
    // must not change the alpha-beta voltage.
    const abc = vec3{ 5.0, -2.5, -2.5 };
    const duties = hfi.svpwm(abc, vdc);
    const ab = appliedVolts(duties, vdc, 0.0);
    const want = alphaBeta(abc);
    try std.testing.expectApproxEqAbs(want[0], ab[0], 1e-4);
    try std.testing.expectApproxEqAbs(want[1], ab[1], 1e-4);
    // Full scale: the observer has to see the bridge's clamp, not the request.
    const sat = appliedVolts(hfi.svpwm(.{ 100.0, -100.0, 0.0 }, vdc), vdc, 0.0);
    try std.testing.expect(@abs(sat[0]) <= vdc);
}

test "alpha-beta of the phase currents matches hfi.clarkeAB" {
    const ia: f32 = 1.3;
    const ib: f32 = -0.4;
    const ab = alphaBeta(.{ ia, ib, -(ia + ib) });
    const want = hfi.clarkeAB(.{ ia, ib });
    try std.testing.expectApproxEqAbs(want[0], ab[0], 1e-6);
    try std.testing.expectApproxEqAbs(want[1], ab[1], 1e-6);
}
