local global = _G
local math = global.math

local Easing = {}

local PI = math.pi
local TWO_PI = 2.0 * math.pi

function Easing.clamp(x, lo, hi)
    if x < lo then return lo end
    if x > hi then return hi end
    return x
end

--- Cubic smoothstep: s(0)=0, s(1)=1, s'(0)=0, s'(1)=0.
function Easing.cubicStep(u)
    u = Easing.clamp(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)
end

--- Cubic interpolation from v0 to v1 over u in [0, 1].
function Easing.cubic(u, v0, v1)
    return v0 + (v1 - v0) * Easing.cubicStep(u)
end

--- Normalized quartic roll-rate bell: b(u) = 30 * u^2 * (1 - u)^2.
--- Exact derivative of quintic smootherstep (10u^3 - 15u^4 + 6u^5).
--- Integral from 0 to 1 is exactly 1.0; b(0)=b(1)=0 and b'(0)=b'(1)=0.
function Easing.quarticBell(u)
    u = Easing.clamp(u, 0.0, 1.0)
    local om = 1.0 - u
    return 30.0 * u * u * om * om
end

--- Quintic smootherstep: S5(0)=0, S5(1)=1, S5'(0)=S5'(1)=0, S5''(0)=S5''(1)=0.
function Easing.quinticStep(u)
    u = Easing.clamp(u, 0.0, 1.0)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
end

--- Wraps an angle in radians to (-pi, pi].
function Easing.wrapAngle(rad)
    local a = (rad + PI) % TWO_PI
    if a <= 0 then
        a = a + TWO_PI
    end
    return a - PI
end

return Easing
