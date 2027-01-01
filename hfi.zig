//! High-frequency signal injection (HFI) rotor position observer.
//!
//! This module is pure math: it does not touch any hardware, so it can be
//! unit tested on the host (`zig build test` runs the observer against a
//! simulated salient PMSM, see the tests at the bottom of the file).
//!
//! # How it works
//!
//! A small high frequency voltage vector is injected along the *estimated*
//! d-axis (pulsating injection):
//!
//!     v_d^ = V_h * cos(w_h*t)      v_q^ = 0
//!
//! For a machine that is inductive at that frequency (w_h*L >> R) the current
//! that comes back, written in the estimated frame, is
//!
//!     i_d^ = (V_h/(2*w_h)) * [ S + D*cos(2*dTh) ] * sin(w_h*t)
//!     i_q^ = (V_h/(2*w_h)) *      D*sin(2*dTh)    * sin(w_h*t)
//!
//! with dTh = theta_true - theta_est, S = 1/Ld + 1/Lq, D = 1/Ld - 1/Lq.
//!
//! Synchronous demodulation (multiply by sin(w_h*t), which is in quadrature
//! with the injected cos()) followed by a low pass filter gives
//!
//!     demod_d = C*(S + D*cos(2*dTh))        demod_q = C*D*sin(2*dTh)
//!     C = V_h/(4*w_h)
//!
//! `demod_d` carries a large rotor independent term (the carrier, C*S) on top
//! of the useful modulation, and it is always positive (S > |D|), so it is
//! used as the normalising scale and the PLL is fed
//!
//!     err = saliency_sign * demod_q / demod_d = D*sin(2*dTh) / (S + D*cos(2*dTh))
//!
//! which is ~ (2*D/S)*dTh around lock. V_h, w_h and the current sensor gain
//! cancel out of this expression, only the saliency ratio D/S of the motor
//! (i.e. the loop gain) is left, hence `saliency_sign`.
//!
//! A tracking PLL (integrating err into speed, then into angle) locks
//! theta_est onto theta_true. Because the error is a function of 2*dTh the
//! observer cannot tell the north pole from the south pole (theta and theta+pi
//! are both stable). Resolving that needs a separate polarity test (a short
//! +/- pulse that saturates the core); until then the reported angle is known
//! modulo pi.
//!
//! DC offsets of the current sensors and the fundamental current do not bias
//! the result: after multiplication by sin(w_h*t) they are zero mean and the
//! low pass filters remove them (they do not even reach the demodulator
//! output, unlike with a rotating injection).

const std = @import("std");

pub const vec2 = @Vector(2, f32);
pub const vec3 = @Vector(3, f32);

pub const tau = 2.0 * std.math.pi;

/// Wrap an angle into [0, tau). Deliberately loop based (no @floor): this is
/// called from the 40 kHz interrupt and floorf is a soft-float call on a
/// Cortex-M4F. The inputs are always within a couple of turns, so the loops
/// run at most once or twice.
pub inline fn wrapTau(a: f32) f32 {
    var r = a;
    while (r >= tau) r -= tau;
    while (r < 0.0) r += tau;
    return r;
}

/// Wrap an angle into [-pi, pi).
pub fn wrapPi(a: f32) f32 {
    return a - tau * @round(a / tau);
}

pub const SinCos = struct { s: f32, c: f32 };

/// Fast single precision sin/cos (quadrant reduction + minimax polynomial,
/// cephes coefficients, ~1e-7 absolute error).
///
/// The builtin `@sin`/`@cos` on f32 reduce the range and evaluate the
/// polynomial in *f64* (see compiler_rt/trig.zig), which is soft-float on a
/// Cortex-M4F and costs thousands of cycles - far too slow for the 40 kHz
/// interrupt. This version is ~30 cycles.
pub inline fn sinCos(x: f32) SinCos {
    const pio2: f32 = 1.5707963267948966;
    const two_over_pi: f32 = 0.6366197723675813;
    // k = nearest integer of x/(pi/2)
    const kf = x * two_over_pi;
    const half: f32 = 0.5;
    const bias: f32 = if (kf >= 0.0) half else -half;
    const ki: i32 = @intFromFloat(kf + bias);
    const r = x - @as(f32, @floatFromInt(ki)) * pio2; // |r| <= pi/4

    const r2 = r * r;
    const S1: f32 = -1.6666654611e-1;
    const S2: f32 = 8.3321608736e-3;
    const S3: f32 = -1.9515295891e-4;
    const C1: f32 = 4.166664568298827e-2;
    const C2: f32 = -1.388731625493765e-3;
    const C3: f32 = 2.443315711809948e-5;

    const sin_r = r + r * r2 * (S1 + r2 * (S2 + r2 * S3));
    const cos_r = 1.0 - 0.5 * r2 + r2 * r2 * (C1 + r2 * (C2 + r2 * C3));

    return switch (ki & 3) {
        0 => .{ .s = sin_r, .c = cos_r },
        1 => .{ .s = cos_r, .c = -sin_r },
        2 => .{ .s = -sin_r, .c = -cos_r },
        else => .{ .s = -cos_r, .c = sin_r },
    };
}

pub inline fn fastSin(x: f32) f32 {
    return sinCos(x).s;
}

pub inline fn fastCos(x: f32) f32 {
    return sinCos(x).c;
}

// ---------------------------------------------------------------------------
// Coordinate transformations (amplitude invariant Clarke, standard Park).
// ---------------------------------------------------------------------------

/// ABC -> ab. C is not needed (ia + ib + ic = 0).
pub fn clarkeAB(ab_in: vec2) vec2 {
    const a, const b = ab_in;
    return .{ a, (a + 2.0 * b) / @sqrt(3.0) };
}

/// ab -> ABC.
pub fn inv_clarke(ab: vec2) vec3 {
    const a, const b = ab;
    const B = -0.5 * a + (@sqrt(3.0) / 2.0) * b;
    const C = -0.5 * a - (@sqrt(3.0) / 2.0) * b;
    return .{ a, B, C };
}

/// ab -> dq.
pub fn park(ab: vec2, theta: f32) vec2 {
    const st, const ct = .{ @sin(theta), @cos(theta) };
    return parkST(ab, st, ct);
}

/// dq -> ab.
pub fn inv_park(dq: vec2, theta: f32) vec2 {
    const st, const ct = .{ @sin(theta), @cos(theta) };
    return invParkST(dq, st, ct);
}

inline fn parkST(ab: vec2, st: f32, ct: f32) vec2 {
    const a, const b = ab;
    return .{ a * ct + b * st, b * ct - a * st };
}

inline fn invParkST(dq: vec2, st: f32, ct: f32) vec2 {
    const d, const q = dq;
    return .{ d * ct - q * st, d * st + q * ct };
}

/// Phase voltages (volts, star point) -> PWM duties in [0, 1] (min/max
/// injection, the same modulation the rest of the firmware uses).
pub fn svpwm(abc: vec3, vdc: f32) vec3 {
    const common = -0.5 * (@reduce(.Max, abc) + @reduce(.Min, abc));
    return std.math.clamp(
        @mulAdd(vec3, abc + @as(vec3, @splat(common)), @splat(1.0 / vdc), @splat(0.5)),
        @as(vec3, @splat(0.0)),
        @as(vec3, @splat(1.0)),
    );
}

// ---------------------------------------------------------------------------
// Filters
// ---------------------------------------------------------------------------

/// Two cascaded one pole low pass filters. Two poles are used because the
/// demodulator output still contains a large component at 2*inject_hz which
/// a single pole would only attenuate by ~20 dB.
pub const Lpf2 = struct {
    y1: f32 = 0.0,
    y2: f32 = 0.0,
    a: f32 = 0.0,

    pub fn init(cutoff_hz: f32, sample_hz: f32) Lpf2 {
        return .{ .a = 1.0 - @exp(-tau * cutoff_hz / sample_hz) };
    }

    pub fn update(self: *Lpf2, x: f32) f32 {
        self.y1 += self.a * (x - self.y1);
        self.y2 += self.a * (self.y1 - self.y2);
        return self.y2;
    }
};

// ---------------------------------------------------------------------------
// Observer
// ---------------------------------------------------------------------------

/// How the carrier is applied.
///
/// `sine` needs the response to be *linear* in voltage: a dead zone clips the
/// sine every cycle, the demodulated signal picks up a phase error and the angle
/// comes out biased - measured as 13 degrees with a 1.2 V knee, and as a loop
/// that never settles on a bridge that has one.
///
/// `square` alternates the full +V and -V and looks at the *difference* between
/// the currents at the ends of two consecutive half periods. A symmetric dead
/// zone subtracts the same amount from both, so it reduces the amplitude and
/// leaves the difference intact, and any DC offset in the current cancels too.
pub const Injection = enum { sine, square };

pub const Config = struct {
    /// Which carrier to use.
    injection: Injection = .sine,

    /// Rate at which `step()` is called, i.e. the PWM (= current sampling)
    /// frequency. With TIM1 centre aligned (CMS = 2), ARR = 2099 and the 84 MHz
    /// timer clock this is 20 kHz: 2 * 2100 / 84 MHz = 50 us per period. The
    /// default is overwritten with the real rate in main.zig (observer_config).
    sample_hz: f32 = 20_000.0,

    /// Injection frequency: a few hundred Hz up to ~1.5 kHz. Must stay well
    /// below `sample_hz` and well above the electrical frequency of the
    /// motor.
    inject_hz: f32 = 1_000.0,

    /// Injected voltage amplitude in volts (peak value along the estimated
    /// d-axis). The resulting high frequency current is roughly
    /// I_h ~ inject_volts / (2*pi*inject_hz*L), e.g. 0.5 V at 1 kHz with
    /// L = 120 uH gives ~0.7 A. Keep I_h at ~10-30% of the rated current, it
    /// is audible and it does produce a small torque ripple.
    inject_volts: f32 = 0.5,

    /// Cut-off of the demodulation low pass filters. Rule of thumb:
    /// inject_hz/10 .. inject_hz/5, and at least ~3x the PLL bandwidth.
    /// Lower = cleaner (less current sensor offset leakage), slower loop.
    demod_lpf_hz: f32 = 100.0,

    /// Tracking PLL gains. The error is err ~ g*dTh with g = 2*D/S (the
    /// saliency ratio, ~0.3 for a typical small BLDC, ~0.7 for an IPM), so
    /// the closed loop is s^2 + g*pll_kp*s + g*pll_ki:
    ///     natural frequency w_n = sqrt(g*pll_ki)   [rad/s]
    ///     damping           zeta = g*pll_kp / (2*w_n)
    /// Defaults give w_n ~ 60 rad/s, zeta ~ 0.8 for g = 0.3.
    /// Tuning at the bench: raise both until the estimate starts to ring,
    /// then halve them. A near non-salient motor (g ~ 0.1) needs ~3x more.
    pll_kp: f32 = 250.0,
    pll_ki: f32 = 12_000.0,

    /// Demodulated carrier amplitude below which the position is considered
    /// unknown. Without this a pure integrator never forgets: one burst of
    /// noise - a supply restart, a shorted phase, the driver waking up - winds
    /// it up and `theta` then creeps along forever with err = 0 and no carrier
    /// at all.
    ///
    /// The value is set from the two sides that matter: a usable HFI signal
    /// (2 ADC counts of ripple in the sweep) demodulates to ~80 mA, and the
    /// glitches seen on real hardware read up to ~12 mA, so 20 mA sits between
    /// them. The sweep in main.zig picks the injection, so anything it accepts
    /// is above this.
    min_mag: f32 = 2e-2,

    /// Clamp of the estimated electrical speed [rad/s].
    max_omega: f32 = tau * 500.0,

    /// +1 when Ld < Lq (normal for IPM/SPM with saliency), -1 when Ld > Lq.
    /// Symptom of the wrong sign: the estimate runs away and saturates at
    /// +/-max_omega.
    saliency_sign: f32 = 1.0,

    /// Calibration offset added to the reported angle [rad]. Use it to trim
    /// the systematic error caused by the current sampling delay/filters.
    angle_trim: f32 = 0.0,
};

pub const Observer = struct {
    cfg: Config,

    /// Estimated electrical angle [rad], wrapped into [0, tau).
    theta: f32 = 0.0,
    /// Estimated electrical speed [rad/s].
    omega: f32 = 0.0,
    /// Integrator state of the type-2 tracking loop [rad/s].
    integral: f32 = 0.0,
    /// Injection phase w_h*t [rad], wrapped into [0, tau).
    inj_phase: f32 = 0.0,

    /// Demodulated (low passed) components: demod_d = C*(S + D*cos2dTh),
    /// demod_q = C*D*sin2dTh. `demod_d` is proportional to the amplitude of
    /// the injected high frequency current [A].
    demod_d: f32 = 0.0,
    demod_q: f32 = 0.0,
    /// |demod_d| - HF current amplitude, tells whether the injection is
    /// strong enough to be measured at all.
    mag: f32 = 0.0,
    /// Normalised error fed to the PLL, ~ (2*D/S)*dTh around lock, clamped to
    /// [-1, 1].
    err: f32 = 0.0,

    lpf_d: Lpf2,
    lpf_q: Lpf2,

    /// Square carrier state: sign of the current half period, the estimate frame
    /// current at the end of the previous one, and whether that is meaningful.
    sq_sign: f32 = 1.0,
    sq_end: vec2 = .{ 0.0, 0.0 },
    sq_valid: bool = false,

    pub fn init(cfg: Config) Observer {
        return .{
            .cfg = cfg,
            .lpf_d = Lpf2.init(cfg.demod_lpf_hz, cfg.sample_hz),
            .lpf_q = Lpf2.init(cfg.demod_lpf_hz, cfg.sample_hz),
        };
    }

    /// Reported (calibrated) electrical angle in [0, tau).
    pub fn angle(self: *const Observer) f32 {
        return wrapTau(self.theta + self.cfg.angle_trim);
    }

    pub fn angleDeg(self: *const Observer) f32 {
        return self.angle() * 180.0 / std.math.pi;
    }

    /// Run one control step: feed the two measured phase currents [A] and get
    /// the three phase voltages [V] that should be applied for this PWM
    /// period.
    pub fn step(self: *Observer, ia: f32, ib: f32) vec3 {
        const cfg = self.cfg;
        const dt = 1.0 / cfg.sample_hz;

        // 1) advance the injection phase
        self.inj_phase = wrapTau(self.inj_phase + tau * cfg.inject_hz * dt);
        const inj = sinCos(self.inj_phase);
        const s_h = inj.s;
        const c_h = inj.c;

        // 2) measured currents in the estimated frame
        const th = sinCos(self.theta);
        const st = th.s;
        const ct = th.c;
        const i_dq = parkST(clarkeAB(.{ ia, ib }), st, ct);

        if (cfg.injection == .square) return self.stepSquare(i_dq, st, ct);

        // 3) synchronous demodulation: the inductive response is in
        //    quadrature with the injected cos(), hence the sin() reference
        self.demod_d = self.lpf_d.update(i_dq[0] * s_h);
        self.demod_q = self.lpf_q.update(i_dq[1] * s_h);

        // 4) normalised angle error. demod_d is the (rotor independent)
        //    carrier amplitude and it scales both channels, so using it as
        //    the normaliser removes the injection amplitude/frequency and the
        //    current sensor gain from the loop gain.
        self.mag = @abs(self.demod_d);
        // The sign of the carrier response is not a property of the algorithm:
        // this board demodulates it negative (dmc steady at -400 where the model
        // gives +0.33), and dividing by a negative demod_d with the wrong
        // saliency_sign is positive feedback - the loop sits at its clamp and the
        // angle spins. Firmware therefore measures which sign converges at boot
        // (calibrate_saliency_sign in main.zig) instead of assuming one, and the
        // gate below only asks whether there is a carrier at all.
        const tracked = self.mag >= cfg.min_mag;
        // The error is the angle of (demod_d, demod_q), not their ratio. Near
        // lock the two agree to first order, so the loop gain is unchanged - but
        // the ratio has a denominator that crosses zero whenever the saliency is
        // a large fraction of the mean response, and this motor measures 60%.
        // There the ratio explodes, flips sign and saturates, which is a lock
        // that comes and goes; atan2 is bounded and well defined everywhere.
        const scale = 2.0 / std.math.pi; // +-1 for +-45 deg of 2*theta error
        self.err = if (tracked)
            std.math.clamp(cfg.saliency_sign * std.math.atan2(self.demod_q, self.demod_d) * scale, -1.0, 1.0)
        else
            0.0;

        // 5) tracking PLL (type 2): err -> speed -> angle. With no carrier
        //    there is no information at all, so hold the angle and clear the
        //    integrator instead of integrating noise.
        if (tracked) {
            self.integral = std.math.clamp(
                self.integral + cfg.pll_ki * self.err * dt,
                -cfg.max_omega,
                cfg.max_omega,
            );
            self.omega = std.math.clamp(
                cfg.pll_kp * self.err + self.integral,
                -cfg.max_omega,
                cfg.max_omega,
            );
            self.theta = wrapTau(self.theta + self.omega * dt);
        } else {
            self.integral = 0.0;
            self.omega = 0.0;
        }

        // 6) inject along the estimated d-axis
        return inv_clarke(invParkST(.{ cfg.inject_volts * c_h, 0.0 }, st, ct));
    }

    /// Square carrier: +V for the first half of the period, -V for the second,
    /// and the position comes from the *difference* between the currents at the
    /// ends of two consecutive halves. A dead zone subtracts the same voltage
    /// from both halves and cancels; so does any DC offset in the current, which
    /// is why this works on a bridge where the sine did not.
    ///
    /// The angle is recovered exactly as before: a half period response along
    /// the estimated d-axis has a q component proportional to sin(2*dTheta) when
    /// the estimate is off by dTheta, because the true inverse inductance matrix
    /// is diagonal in the rotor frame and not in ours.
    fn stepSquare(self: *Observer, i_dq: vec2, st: f32, ct: f32) vec3 {
        const cfg = self.cfg;
        const half: f32 = if (self.inj_phase < std.math.pi) 1.0 else -1.0;

        if (half != self.sq_sign) {
            if (self.sq_valid) {
                // Both halves referred to +V, so the common part drops out.
                const d = vec2{
                    self.sq_sign * (i_dq[0] - self.sq_end[0]),
                    self.sq_sign * (i_dq[1] - self.sq_end[1]),
                };
                self.demod_d = d[0];
                self.demod_q = d[1];
                self.mag = @sqrt(d[0] * d[0] + d[1] * d[1]);
                const tracked = self.mag >= cfg.min_mag;
                self.err = if (tracked)
                    std.math.clamp(cfg.saliency_sign * std.math.atan2(d[1], d[0]) * (2.0 / std.math.pi), -1.0, 1.0)
                else
                    0.0;
                if (tracked) {
                    // One update per half period, not per sample.
                    const dt_half = 1.0 / (2.0 * cfg.inject_hz);
                    self.integral = std.math.clamp(
                        self.integral + cfg.pll_ki * self.err * dt_half,
                        -cfg.max_omega,
                        cfg.max_omega,
                    );
                    self.omega = std.math.clamp(cfg.pll_kp * self.err + self.integral, -cfg.max_omega, cfg.max_omega);
                    self.theta = wrapTau(self.theta + self.omega * dt_half);
                } else {
                    self.integral = 0.0;
                    self.omega = 0.0;
                }
            }
            self.sq_end = i_dq;
            self.sq_sign = half;
            self.sq_valid = true;
            const th = sinCos(self.theta);
            return inv_clarke(invParkST(.{ cfg.inject_volts * half, 0.0 }, th.s, th.c));
        }

        return inv_clarke(invParkST(.{ cfg.inject_volts * half, 0.0 }, st, ct));
    }
};

// ---------------------------------------------------------------------------
// Tests: run the observer against a simulated salient PMSM.
// ---------------------------------------------------------------------------

/// Very simple salient PMSM / RL model, just enough to exercise the observer:
///   v_d = R*i_d + Ld*di_d/dt - w*Lq*i_q
///   v_q = R*i_q + Lq*di_q/dt + w*Ld*i_d + w*flux
/// What a phase voltage has to beat before anything conducts.
fn deadZone(v: f32, knee: f32) f32 {
    if (knee <= 0) return v;
    const sign: f32 = if (v >= 0) 1.0 else -1.0;
    return sign * @max(0.0, @abs(v) - knee);
}

pub const Motor = struct {
    ld: f32 = 120e-6,
    lq: f32 = 200e-6,
    rs: f32 = 0.15,
    flux: f32 = 0.0,
    theta: f32 = 0.0,
    omega: f32 = 0.0,
    i_d: f32 = 0.0,
    i_q: f32 = 0.0,
    /// Current sensor offset errors.
    offset_a: f32 = 0.0,
    offset_b: f32 = 0.0,
    /// Dead zone of the bridge: nothing conducts until the phase voltage beats
    /// it. Measured on the real board as 1.2 to 2.3 V of knee in the I-V curve.
    knee: f32 = 0.0,
    /// Threshold of phase A alone, when it differs from the others. The bench
    /// board has exactly this: phase A's path starts at about 1.5 V, B and C at
    /// about 1 V, so an amplitude that suits B puts nothing through A.
    knee_a: f32 = 0.0,
    /// Per phase current gain, to model a leg that carries less than the
    /// others - a phase with a bad joint reads exactly like this.
    gain_a: f32 = 1.0,
    gain_b: f32 = 1.0,
    /// Peak white noise added to the measured currents [A]. The real board shows
    /// 79 counts of raw ripple on a 3 A carrier, so roughly a tenth of it is
    /// noise, switching residue and quantisation.
    noise: f32 = 0.0,
    rng: u32 = 0x1234_5678,
    /// Flip the sign of the currents, which is what a demodulator whose
    /// reference sat on the wrong half of the carrier sees.
    invert: bool = false,

    fn nextRand(self: *Motor) f32 {
        self.rng = self.rng *% 1664525 +% 1013904223;
        const u: f32 = @floatFromInt(self.rng >> 8);
        return u / 8388608.0 - 1.0; // -1 .. 1
    }

    pub fn step(self: *Motor, v_abc_in: vec3, dt: f32) void {
        const knee_phase_a = if (self.knee_a > 0.0) self.knee_a else self.knee;
        const v_abc: vec3 = .{
            deadZone(v_abc_in[0], knee_phase_a),
            deadZone(v_abc_in[1], self.knee),
            deadZone(v_abc_in[2], self.knee),
        };
        const v_dq = park(clarkeAB(.{ v_abc[0], v_abc[1] }), self.theta);
        const di_d = (v_dq[0] - self.rs * self.i_d + self.omega * self.lq * self.i_q) / self.ld;
        const di_q = (v_dq[1] - self.rs * self.i_q - self.omega * self.ld * self.i_d - self.omega * self.flux) / self.lq;
        self.i_d += di_d * dt;
        self.i_q += di_q * dt;
        self.theta = wrapTau(self.theta + self.omega * dt);
    }

    pub fn currents(self: *Motor) vec2 {
        const ab = inv_park(.{ self.i_d, self.i_q }, self.theta);
        // ia = i_alpha, ib = (sqrt(3)*i_beta - i_alpha)/2
        const sign: f32 = if (self.invert) -1.0 else 1.0;
        const ia = ab[0] * self.gain_a * sign + self.offset_a + self.noise * self.nextRand();
        const ib = (@sqrt(3.0) * ab[1] - ab[0]) / 2.0 * self.gain_b * sign + self.offset_b + self.noise * self.nextRand();
        return .{ ia, ib };
    }
};

/// Angle error of the observer folded into [-pi/2, pi/2), because the HFI
/// observer is known up to theta -> theta + pi.
fn foldedError(est: f32, truth: f32) f32 {
    return 0.5 * wrapPi(2.0 * (est - truth));
}

const Stats = struct {
    /// Worst and RMS folding angle error over the measurement window.
    max_err: f32,
    rms_err: f32,
    /// Mean estimated speed over the measurement window.
    mean_omega: f32,
};

/// Run `settle` steps, then measure for `measure` steps.
fn run(obs: *Observer, motor: *Motor, settle: usize, measure: usize) Stats {
    const dt = 1.0 / obs.cfg.sample_hz;
    var max_err: f32 = 0.0;
    var sum_sq: f32 = 0.0;
    var sum_w: f32 = 0.0;

    for (0..settle + measure) |n| {
        const i = motor.currents();
        const v_abc = obs.step(i[0], i[1]);
        motor.step(v_abc, dt);
        if (n >= settle) {
            const e = foldedError(obs.theta, motor.theta);
            max_err = @max(max_err, @abs(e));
            sum_sq += e * e;
            sum_w += obs.omega;
        }
    }
    const n: f32 = @floatFromInt(measure);
    return .{ .max_err = max_err, .rms_err = @sqrt(sum_sq / n), .mean_omega = sum_w / n };
}

test "observer locks onto a stationary rotor from any start angle" {
    for ([_]f32{ 0.0, 0.6, 1.4, 2.9, -2.6 }) |true_angle| {
        var motor = Motor{ .theta = wrapTau(true_angle), .offset_a = 0.1, .offset_b = -0.08 };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 12_000, 4_000); // 300 ms + 100 ms measured
        try std.testing.expect(s.max_err < 0.02); // ~1 deg
        try std.testing.expect(@abs(s.mean_omega) < 1.0);
        try std.testing.expect(obs.mag > 1e-4); // the injection is measurable
    }
}

test "observer ignores large current sensor offsets" {
    for ([_]f32{ 0.2, 1.0, 3.0 }) |off| {
        var motor = Motor{ .theta = 1.0, .offset_a = off, .offset_b = -0.7 * off };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 12_000, 4_000);
        try std.testing.expect(s.max_err < 0.05);
    }
}

test "observer tracks a rotating rotor" {
    for ([_]f32{ 5.0, 20.0, 60.0 }) |omega| {
        var motor = Motor{ .theta = 0.3, .omega = omega, .flux = 0.004 };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 8_000, 8_000);
        try std.testing.expect(s.max_err < 0.05);
        try std.testing.expect(@abs(s.mean_omega - omega) < 1.0);
    }
}

test "saliency_sign fixes a motor with Ld > Lq" {
    // with the default (+1) the estimate runs away and saturates
    {
        var motor = Motor{ .ld = 200e-6, .lq = 90e-6, .theta = 0.6 };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 8_000, 2_000);
        try std.testing.expect(s.rms_err > 0.3);
    }
    // with -1 it locks like every other motor
    {
        var motor = Motor{ .ld = 200e-6, .lq = 90e-6, .theta = 0.6 };
        var obs = Observer.init(.{ .saliency_sign = -1.0 });
        const s = run(&obs, &motor, 12_000, 4_000);
        try std.testing.expect(s.max_err < 0.02);
    }
}

test "a strongly salient motor locks, although its ratio has a zero" {
    // 60% saliency measured on the bench motor: the carrier term swings through
    // zero over an electrical revolution, so demod_q/demod_d has a pole and the
    // old normaliser saturated there. atan2 keeps the error bounded and the loop
    // keeps its head.
    var motor = Motor{ .ld = 60e-6, .lq = 200e-6, .theta = 0.7 };
    var obs = Observer.init(.{});
    const s = run(&obs, &motor, 12_000, 4_000);
    try std.testing.expect(obs.mag > 1e-3);
    try std.testing.expect(s.max_err < 0.1);
}

test "measurement noise does not unlock the loop" {
    // The board shows about 79 counts of raw ripple on a 3 A carrier; a quarter
    // of the carrier as noise costs seven degrees of worst case error and no
    // loss of lock, so the loop is not what was wrong with the signal.
    for ([_]f32{ 0.05, 0.2, 0.4 }) |noise| {
        var motor = Motor{ .theta = 1.3, .noise = noise };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 12_000, 4_000);
        try std.testing.expect(s.max_err < 0.2);
    }
}

test "a knee biases the angle even when the carrier climbs over it" {
    // Measured with this model: 1.2 V of knee against the 0.5 V default carrier
    // leaves the bridge conducting for no part of the cycle - which is what
    // every frequency of the first sweep read as zero current.
    {
        var motor = Motor{ .theta = 0.9, .knee = 1.2 };
        var obs = Observer.init(.{});
        _ = run(&obs, &motor, 8_000, 2_000);
        try std.testing.expect(obs.mag < 1e-5);
    }
    // Sized above the knee it conducts, and the clipped carrier demodulates to
    // the wrong angle: ~13 degrees of bias that no loop tuning removes.
    // Climbing over the knee is necessary and not sufficient - the bridge has to
    // be linear in the first place.
    {
        var motor = Motor{ .theta = 0.9, .knee = 1.2 };
        var obs = Observer.init(.{ .inject_volts = 3.0 });
        const s = run(&obs, &motor, 12_000, 4_000);
        try std.testing.expect(obs.mag > 0.3);
        try std.testing.expect(s.rms_err > 0.15);
    }
}

test "a square carrier is exact on a clean bridge" {
    for ([_]f32{ 1.0, 1.5, 2.5 }) |volts| {
        var motor = Motor{ .theta = 0.9 };
        var obs = Observer.init(.{ .injection = .square, .inject_hz = 1000.0, .inject_volts = volts });
        const s = run(&obs, &motor, 16_000, 8_000);
        try std.testing.expect(s.max_err < 0.02);
        try std.testing.expect(obs.mag > 1e-3);
    }
}

test "a square carrier cannot repair a per phase threshold" {
    // This is the measurement that decided against the square carrier as a cure
    // for this bench's bridge. The knee here is not dead time, it is a
    // conduction threshold in series with every phase.
    //
    // A vector of V puts V on one phase and V/2 on the other two. Below twice
    // the knee those two do not conduct, the vector has no return path, and
    // there is nothing to demodulate at all.
    {
        var motor = Motor{ .theta = 0.9, .knee = 1.2 };
        var obs = Observer.init(.{ .injection = .square, .inject_hz = 1000.0, .inject_volts = 1.5 });
        _ = run(&obs, &motor, 16_000, 2_000);
        try std.testing.expect(obs.mag < 1e-4);
    }
    // Above twice the knee the carrier runs, and the threshold still bends the
    // vector: thirteen degrees of bias, the same the sine showed. Changing the
    // shape of the carrier does not remove a series threshold; removing it does.
    {
        var motor = Motor{ .theta = 0.9, .knee = 1.2 };
        var obs = Observer.init(.{ .injection = .square, .inject_hz = 1000.0, .inject_volts = 2.5 });
        const s = run(&obs, &motor, 16_000, 8_000);
        try std.testing.expect(obs.mag > 1.0);
        try std.testing.expect(s.rms_err > 0.15);
    }
}

test "a lopsided phase biases the angle in proportion" {
    // The bridge this bring-up fought had one leg carrying a fraction of the
    // others, and it moved when the board was touched. A tenth of asymmetry is
    // already three degrees, half of it is ten, and the error grows from there.
    // It is a bias, not a gain error, so it cannot be tuned away - it can only
    // be measured (the sweep does) or fixed.
    var prev: f32 = 0.0;
    for ([_]f32{ 0.9, 0.8, 0.6, 0.2 }) |gain_a| {
        var motor = Motor{ .theta = 2.0, .gain_a = gain_a };
        var obs = Observer.init(.{});
        const s = run(&obs, &motor, 12_000, 4_000);
        try std.testing.expect(s.rms_err > 0.05);
        try std.testing.expect(s.rms_err > prev);
        prev = s.rms_err;
    }
}

test "injection frequency and amplitude do not change the loop gain" {
    // the normalised error makes the observer insensitive to V_h and w_h
    var motor = Motor{ .theta = 2.2 };
    var obs = Observer.init(.{ .inject_hz = 500.0, .inject_volts = 1.5 });
    const s = run(&obs, &motor, 12_000, 4_000);
    try std.testing.expect(s.max_err < 0.02);
}

test "fastSin/fastCos match the builtins" {
    // whole range the observer uses (angles are wrapped into [0, tau)) plus
    // some slack on both sides
    var i: i32 = -800;
    while (i <= 800) : (i += 1) {
        const x = @as(f32, @floatFromInt(i)) * 0.01; // -8 .. 8 rad
        const sc = sinCos(x);
        try std.testing.expect(@abs(sc.s - @sin(x)) < 1e-6);
        try std.testing.expect(@abs(sc.c - @cos(x)) < 1e-6);
    }
}

test "transformations are consistent" {
    const theta = 0.9;
    const dq = vec2{ 1.5, -0.7 };
    const ab = inv_park(dq, theta);
    try std.testing.expectApproxEqAbs(dq[0], park(ab, theta)[0], 1e-6);
    try std.testing.expectApproxEqAbs(dq[1], park(ab, theta)[1], 1e-6);

    const abc = inv_clarke(ab);
    try std.testing.expectApproxEqAbs(0.0, @reduce(.Add, abc), 1e-6);
    try std.testing.expectApproxEqAbs(ab[0], clarkeAB(.{ abc[0], abc[1] })[0], 1e-6);
    try std.testing.expectApproxEqAbs(ab[1], clarkeAB(.{ abc[0], abc[1] })[1], 1e-6);
}

test "svpwm stays in the linear range and is centred" {
    const d = svpwm(.{ 1.0, -0.5, -0.5 }, 20.0);
    try std.testing.expectApproxEqAbs(0.5375, d[0], 1e-5);
    try std.testing.expectApproxEqAbs(0.4625, d[1], 1e-5);
    try std.testing.expectApproxEqAbs(1.0, d[0] + @min(d[1], d[2]), 1e-5);
    // clipping
    const sat = svpwm(.{ 100.0, -100.0, 0.0 }, 20.0);
    try std.testing.expectApproxEqAbs(1.0, sat[0], 1e-5);
    try std.testing.expectApproxEqAbs(0.0, @min(sat[1], sat[2]), 1e-5);
}

test "a wound up integrator does not creep along when the carrier disappears" {
    // This is what the second serial log showed: a power supply restart put a
    // short burst of nonsense into the current sensors, the PLL integral
    // saturates, and afterwards - with err = 0 and hf = 0 - the reported
    // position kept walking (67, 137, 207, ... degrees) because a type 2 loop
    // has no way to forget.
    var obs = Observer.init(.{ .sample_hz = 20_000.0 });
    obs.integral = 3.0;
    obs.omega = 3.0;
    const held = obs.theta;

    var i: u32 = 0;
    while (i < 4_000) : (i += 1) _ = obs.step(0.0, 0.0);

    try std.testing.expectEqual(@as(f32, 0.0), obs.integral);
    try std.testing.expectEqual(@as(f32, 0.0), obs.omega);
    try std.testing.expectEqual(held, obs.theta);
    try std.testing.expectEqual(@as(f32, 0.0), obs.err);
}

/// A bridge with a per phase conduction threshold cannot be driven with any
/// shape of carrier: a vector of V puts V/2 on two of the three phases, and any
/// angle worth measuring puts one of them near zero, where the threshold eats
/// it. This is why the sine gave 13 degrees and the square carrier gave nothing.
///
/// What the threshold cannot survive is being *subtracted*. Take the current
/// slope along one axis at two amplitudes: v_eff = V - vth, so
///     slope(V1) - slope(V2) = (V1 - V2) / L
/// with the threshold gone. Two axes give cos(2*theta) and therefore the axis;
/// the direction needs the boot calibration or the previous position.
fn slopeAlong(motor: *Motor, v: vec3, axis: u8, settle: usize, measure: usize, dt: f32) f32 {
    var k: usize = 0;
    while (k < settle) : (k += 1) motor.step(v, dt);
    const c0 = axisCurrent(motor, axis);
    k = 0;
    while (k < measure) : (k += 1) motor.step(v, dt);
    const c1 = axisCurrent(motor, axis);
    return (c1 - c0) / (@as(f32, @floatFromInt(measure)) * dt);
}

fn axisCurrent(motor: *Motor, axis: u8) f32 {
    const ia = motor.currents()[0];
    const ib = motor.currents()[1];
    return if (axis == 0) ia else (ia + 2.0 * ib) / @sqrt(3.0);
}

fn decay(motor: *Motor, dt: f32) void {
    var k: usize = 0;
    while (k < 800) : (k += 1) motor.step(.{ 0.0, 0.0, 0.0 }, dt);
}

test "two amplitude slopes cancel a per phase threshold" {
    const dt = 1.0 / 40_000.0;
    const theta: f32 = 0.9;
    const sq3 = @sqrt(3.0) / 2.0;

    // L along an axis, from the difference of the slopes at 3 V and 4 V. Both
    // amplitudes keep the two "return" phases above a 1.2 V threshold (V/2 is
    // 1.5 V and 2 V); below twice the knee there is no conduction and no method.
    const Measure = struct {
        fn la(m: *Motor) f32 {
            decay(m, dt);
            const lo = slopeAlong(m, .{ 3.0, -1.5, -1.5 }, 0, 1, 2, dt);
            decay(m, dt);
            const hi = slopeAlong(m, .{ 4.0, -2.0, -2.0 }, 0, 1, 2, dt);
            return 1.0 / ((hi - lo) / 1.0);
        }
        fn lb(m: *Motor) f32 {
            decay(m, dt);
            const lo = slopeAlong(m, .{ 0.0, 3.0 * sq3, -3.0 * sq3 }, 1, 1, 2, dt);
            decay(m, dt);
            const hi = slopeAlong(m, .{ 0.0, 4.0 * sq3, -4.0 * sq3 }, 1, 1, 2, dt);
            return 1.0 / ((hi - lo) / 1.0);
        }
    };

    var clean = Motor{ .theta = theta };
    const la_clean = Measure.la(&clean);
    const lb_clean = Measure.lb(&clean);
    var knee = Motor{ .theta = theta, .knee = 1.2 };
    const la_knee = Measure.la(&knee);
    const lb_knee = Measure.lb(&knee);

    std.debug.print("clean {d:.0}/{d:.0} uH knee {d:.0}/{d:.0} uH\n", .{ la_clean * 1e6, lb_clean * 1e6, la_knee * 1e6, lb_knee * 1e6 });

    // The threshold changes the answer by nothing: that is the whole point.
    try std.testing.expect(@abs(la_knee - la_clean) / la_clean < 0.02);
    try std.testing.expect(@abs(lb_knee - lb_clean) / lb_clean < 0.02);

    // And the axis comes out of two inductances: cos(2*theta) is proportional to
    // (1/La - 1/Lb) and the constant of proportionality is fixed by the motor.
    const xa = 1.0 / la_knee;
    const xb = 1.0 / lb_knee;
    const d_x = 1.0 / knee.ld - 1.0 / knee.lq;
    const cos2 = (xa - xb) / d_x;
    const est = 0.5 * std.math.acos(std.math.clamp(cos2, -1.0, 1.0));
    std.debug.print("angle from inductances: {d:.3} rad, truth {d:.3}\n", .{ est, theta });
    try std.testing.expect(@abs(est - theta) < 0.05);
}
