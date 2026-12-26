local global = _G
local math = global.math
local require = global.require

local Vec3 = require("forceedit.math.vec3")

local Sampler = {}

--- Finds the sample index closest to a target arcLength (starting search from startIdx).
local function findIndexAtArc(samples, targetArc, startIdx)
    local n = #samples
    local i = startIdx
    while i < n and samples[i].arcLength < targetArc do
        i = i + 1
    end
    if i > startIdx then
        local dPrev = math.abs(samples[i - 1].arcLength - targetArc)
        local dCurr = math.abs(samples[i].arcLength - targetArc)
        if dPrev < dCurr then
            return i - 1
        end
    end
    return i
end

--- Resamples dense FVD trajectory samples into clean PC2 track segment join points.
--- Uses target uniform segment length (e.g. 2m, 4m, 6m, 8m) evenly distributed across
--- the section, subdividing further if a segment bends or rolls past safety thresholds
--- (critical for smooth vertical loops and fast rolls).
---@param samples table[]
---@param opts table? { targetLength, maxAngleRad, maxRollRad }
---@return table[] joinPoints
function Sampler.Resample(samples, opts)
    local n = #samples
    if n <= 2 then
        return samples
    end

    opts = opts or {}
    local targetLen = math.max(1.0, opts.targetLength or 4.0)
    local maxAngle = opts.maxAngleRad or math.rad(20.0)
    local maxRoll = opts.maxRollRad or math.rad(25.0)

    local totalLen = samples[n].arcLength
    if totalLen < 1e-4 then
        return { samples[1], samples[n] }
    end

    -- Compute total bend and roll along the trajectory to guarantee enough segments for loops/rolls
    local totalAngle = 0.0
    local totalRoll = 0.0
    for i = 2, n do
        totalAngle = totalAngle + Vec3.angleBetween(samples[i - 1].F, samples[i].F)
        totalRoll = totalRoll + math.abs(samples[i].rollRate) * (samples[i].t - samples[i - 1].t)
    end

    local countByLen = math.max(1, math.floor((totalLen / targetLen) + 0.5))
    local countByAngle = math.max(1, math.ceil(totalAngle / maxAngle))
    local countByRoll = math.max(1, math.ceil(totalRoll / maxRoll))
    local numSegments = math.max(countByLen, countByAngle, countByRoll)

    -- Cap so pieces never get absurdly tiny (< 1.0m) unless the whole section is < 1.0m
    if totalLen >= 1.0 then
        local maxSegs = math.max(1, math.floor(totalLen / 1.0))
        if numSegments > maxSegs then
            numSegments = maxSegs
        end
    end

    local result = { samples[1] }
    local searchStart = 2
    for seg = 1, numSegments - 1 do
        local targetArc = (totalLen * seg) / numSegments
        local idx = findIndexAtArc(samples, targetArc, searchStart)
        if idx >= n then
            idx = n - 1
        end
        if idx > searchStart - 1 then
            result[#result + 1] = samples[idx]
            searchStart = idx + 1
        end
    end
    result[#result + 1] = samples[n]

    return result
end

return Sampler
