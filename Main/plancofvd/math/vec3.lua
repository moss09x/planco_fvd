local global = _G
local math = global.math

local Vec3 = {}

function Vec3.new(x, y, z)
    return { x = x or 0, y = y or 0, z = z or 0 }
end

function Vec3.add(a, b)
    return { x = a.x + b.x, y = a.y + b.y, z = a.z + b.z }
end

function Vec3.sub(a, b)
    return { x = a.x - b.x, y = a.y - b.y, z = a.z - b.z }
end

function Vec3.scale(v, s)
    return { x = v.x * s, y = v.y * s, z = v.z * s }
end

function Vec3.dot(a, b)
    return a.x * b.x + a.y * b.y + a.z * b.z
end

function Vec3.cross(a, b)
    return {
        x = a.y * b.z - a.z * b.y,
        y = a.z * b.x - a.x * b.z,
        z = a.x * b.y - a.y * b.x,
    }
end

function Vec3.lenSq(v)
    return v.x * v.x + v.y * v.y + v.z * v.z
end

function Vec3.len(v)
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
end

function Vec3.normalize(v)
    local l = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
    if l < 1e-12 then
        return { x = 0, y = 0, z = 1 }
    end
    local inv = 1.0 / l
    return { x = v.x * inv, y = v.y * inv, z = v.z * inv }
end

--- Rodrigues' rotation formula: rotates vector v around unit axis k by angle (radians).
function Vec3.rotateAxis(v, k, angle)
    if math.abs(angle) < 1e-12 then
        return { x = v.x, y = v.y, z = v.z }
    end
    local c = math.cos(angle)
    local s = math.sin(angle)
    local kxv = Vec3.cross(k, v)
    local kdv = Vec3.dot(k, v)
    local oneMinusC = 1.0 - c
    return {
        x = v.x * c + kxv.x * s + k.x * kdv * oneMinusC,
        y = v.y * c + kxv.y * s + k.y * kdv * oneMinusC,
        z = v.z * c + kxv.z * s + k.z * kdv * oneMinusC,
    }
end

--- Orthonormalizes a right-handed Cobra frame (F, R, U) where F x R = U.
function Vec3.orthonormalize(F, R)
    local f = Vec3.normalize(F)
    -- Remove F component from R
    local rProj = Vec3.sub(R, Vec3.scale(f, Vec3.dot(R, f)))
    local r = Vec3.normalize(rProj)
    local u = Vec3.normalize(Vec3.cross(f, r))
    -- Re-derive r = u x f for exact orthogonality
    r = Vec3.normalize(Vec3.cross(u, f))
    return f, r, u
end

--- Computes the world-space roll (bank) angle in radians of frame (F, R, U).
--- Upright (U pointing maximally toward +Y) = 0, inverted = +/- pi.
--- Returns nil when track is nearly vertical (|F.y| > 0.995).
function Vec3.worldRoll(F, R, U)
    if math.abs(F.y) > 0.995 then
        return nil
    end
    -- World Y = (0, 1, 0); Y x F = (F.z, 0, -F.x)
    -- Wait: let's check Cobra basis: F = (0,0,1), R = (1,0,0), U = (0,1,0).
    -- Y x F = (1*1 - 0, 0, 0 - 1*0) = (1, 0, 0) = +R!
    local levelR = Vec3.normalize({ x = F.z, y = 0, z = -F.x })
    local levelU = Vec3.normalize(Vec3.cross(F, levelR))
    local cosRoll = Vec3.dot(R, levelR)
    local sinRoll = Vec3.dot(R, levelU)
    return math.atan(sinRoll, cosRoll)
end

--- Computes the world-space pitch angle in radians of forward vector F (-pi/2 to +pi/2).
--- +pi/2 = straight up, 0 = level horizontal, -pi/2 = straight down.
function Vec3.worldPitch(F)
    local fy = F.y
    if fy > 1.0 then fy = 1.0 elseif fy < -1.0 then fy = -1.0 end
    return math.asin(fy)
end

--- Computes the world-space heading (yaw) angle in radians of forward vector F (-pi to +pi).
--- Returns nil when track is nearly vertical (|F.y| > 0.995).
function Vec3.worldYaw(F)
    if math.abs(F.y) > 0.995 then
        return nil
    end
    return math.atan(F.x, F.z)
end

--- Returns the angle in radians between two unit vectors.
function Vec3.angleBetween(a, b)
    local d = Vec3.dot(a, b)
    if d > 1.0 then d = 1.0 elseif d < -1.0 then d = -1.0 end
    return math.acos(d)
end

return Vec3
