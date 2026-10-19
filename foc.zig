const vec2 = @Vector(2, f32);
const vec3 = @Vector(3, f32);

const _pid = struct {
    k_p: f32,
    k_i: f32,
    k_d: f32,

    integral: f32 = 0.0,
    prev_err: f32 = 0.0,

    fn update(self: *@This(), err: f32, dt: f32) f32 {
        const p = self.k_p * err;
        self.integral += err * dt;
        const i = self.k_i * self.integral;
        const d = self.k_d * ((err - self.prev_error) / dt);

        self.prev_err = err;
        return p + i + d;
    }
};

const control_type = enum {
    position,
    speed,
    torque,
};

/// ABC to ab. C is omitted
fn _clarke(ABC: vec3) vec2 {
    const A, const B, _ = ABC;
    return .{ A, (1 / @sqrt(3)) * (A + 2 * B) };
}

/// ab to ABC
fn _inv_clarke(ab: vec2) vec3 {
    const a, const b = ab;
    const B = (-0.5) * a + (@sqrt(3) / 2) * b;
    const C = (-0.5) * a - (@sqrt(3) / 2) * b;
    return .{ a, B, C };
}

/// ab to dq
fn _park(ab: vec2, theta: f32) vec2 {
    const a, const b = ab;
    const st, const ct = .{ @sin(theta), @cos(theta) };
    return .{ (b * st + a * ct), (b * ct - a * st) };
}

/// dq to ab
fn _inv_park(dq: vec2, theta: f32) vec2 {
    const d, const q = dq;
    const st, const ct = .{ @sin(theta), @cos(theta) };
    return .{ (d * ct - q * st), (d * st + q * st) };
}

/// ABC to PWM duties
fn _svpwm(ABC: vec3, vdc: f32) vec3 {
    const A, const B, const C = ABC;
    const inv_vdc = 1 / vdc;

    const max = @max(A, B, C);
    const min = @min(A, B, C);
    const common = (-0.5) * (max + min);

    return .{
        @min(@max(0.5 + inv_vdc * (A + common), 0.0), 1.0),
        @min(@max(0.5 + inv_vdc * (B + common), 0.0), 1.0),
        @min(@max(0.5 + inv_vdc * (C + common), 0.0), 1.0),
    };
}

const foc = struct {
    d: f32,
    q: f32,
    theta: f32,

    dpid: _pid,
    qpid: _pid,

    fn loop(self: *@This(), input: f32, vdc: f32) void {
        _ = input;
        _ = _svpwm(_inv_clarke(_inv_park(.{ 0, 0 }, self.theta)), vdc);
    }
};

const foc_hfi = struct {
    state: struct {
        theta: f32,
        d: f32,
        q: f32,
        duties: vec3,
    },

    config: struct {
        d_pid: _pid,
        q_pid: _pid,
        ctl_type: enum { position, speed, torque },
    },

    fn park_clarke(self: *@This(), read_A: f32, read_B: f32) vec2 {
        const st, const ct = .{ @sin(self.state.theta), @cos(self.state.theta) };

        const a = read_A;
        const b = (1 / @sqrt(3)) * (read_A + 2 * read_B);

        return .{ (b * st + a * ct), (b * ct - a * st) };
    }

    fn inv_park_clarke(self: *@This()) vec3 {
        const st, const ct = .{ @sin(self.state.theta), @cos(self.state.theta) };

        const a = self.state.d * ct - self.state.q * st;
        const b = self.state.d * st + self.state.q * st;

        const B = (-0.5) * a + (@sqrt(3) / 2) * b;
        const C = (-0.5) * a - (@sqrt(3) / 2) * b;

        return .{ a, B, C };
    }

    fn svpwm(self: *@This(), vdc: f32) void {
        const A, const B, const C = inv_park_clarke(self);
        const inv_vdc = 1 / vdc;

        const max = @max(A, B, C);
        const min = @min(A, B, C);
        const common = (-0.5) * (max + min);

        self.state.duties = .{
            @min(@max(0.5 + inv_vdc * (A + common), 0.0), 1.0),
            @min(@max(0.5 + inv_vdc * (B + common), 0.0), 1.0),
            @min(@max(0.5 + inv_vdc * (C + common), 0.0), 1.0),
        };
    }

    fn loop(self: *@This(), vdc: f32) void {
        self.svpwm(vdc);
    }
};
