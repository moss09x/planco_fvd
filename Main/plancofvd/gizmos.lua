local global = _G
local math = global.math
local require = global.require

local Easing = require("plancofvd.math.easing")
local Solver = require("plancofvd.math.solver")

local Gizmos = {}

-- Handle mapping constants:
-- Pitch handle (delta slope, deg): dragging UP (negative deltaSlope in Cobra) increases Vert G.
-- 10 deg/g with centered 0-deg baseline gives +/-9.0 g range inside PC2's +/-90 deg handle span!
Gizmos.DEG_PER_VERT_G = 10.0
Gizmos.MIN_VERT_G = -3.0
Gizmos.MAX_VERT_G = 6.5

-- Yaw handle (delta curve, deg): 20 deg/g gives +/-4.5 g lateral range inside +/-90 deg span.
Gizmos.DEG_PER_LAT_G = 20.0
Gizmos.MIN_LAT_G = -3.0
Gizmos.MAX_LAT_G = 3.0

-- Length handle (nLength, meters): 10m -> 1.0 sec
Gizmos.SEC_PER_METER = 0.1
Gizmos.MIN_DURATION = 0.1
Gizmos.MAX_DURATION = 6.0

--- Maps PC2's native TrackEditValues build data (tData) into PlanCoFVD solver targets.
--- Supports both Force mode and World Angle mode for Pitch and Yaw!
---@param tData table { nSlope, nCurve, nBank, nLength }
---@param baseline table { slope, curve, bank, worldPitch, worldYaw }
---@param rollMode string Solver.ROLL_*
---@param startState table? { gN, gL, rollRate }
---@param pitchMode string? Solver.AXIS_FORCE | Solver.AXIS_ANGLE
---@param yawMode string? Solver.AXIS_FORCE | Solver.AXIS_ANGLE
---@return table { endGn, endGl, targetPitch, targetYaw, rollValue, duration }
function Gizmos.MapHandleData(tData, baseline, rollMode, startState, pitchMode, yawMode)
    local sGn = (startState and startState.gN) or 1.0
    local sGl = (startState and startState.gL) or 0.0
    local sRollRate = (startState and startState.rollRate) or 0.0

    local baseSlope = (baseline and baseline.slope) or 0.0
    local baseCurve = (baseline and baseline.curve) or 0.0
    local baseBank = (baseline and baseline.bank) or 0.0
    local baseWorldPitch = (baseline and baseline.worldPitch) or 0.0
    local baseWorldYaw = (baseline and baseline.worldYaw) or 0.0

    -- Negate deltaSlope so dragging the pitch handle UP increases Vertical G / Pitch Angle.
    local deltaSlopeDeg = math.deg((tData.nSlope or baseSlope) - baseSlope)
    local deltaCurveDeg = math.deg((tData.nCurve or baseCurve) - baseCurve)
    local bankRad = tData.nBank or baseBank
    local deltaBankRad = bankRad - baseBank
    local lengthM = tData.nLength or 10.0

    local endGn = Easing.clamp(sGn - (deltaSlopeDeg / Gizmos.DEG_PER_VERT_G), Gizmos.MIN_VERT_G, Gizmos.MAX_VERT_G)
    local endGl = Easing.clamp(sGl + (deltaCurveDeg / Gizmos.DEG_PER_LAT_G), Gizmos.MIN_LAT_G, Gizmos.MAX_LAT_G)
    local duration = Easing.clamp(lengthM * Gizmos.SEC_PER_METER, Gizmos.MIN_DURATION, Gizmos.MAX_DURATION)

    local targetPitch = nil
    if pitchMode == Solver.AXIS_ANGLE then
        -- Whole-degree world pitch target (-85 to +85 deg; 0 = dead level horizontal)
        local rawPitchDeg = math.deg(baseWorldPitch) - deltaSlopeDeg
        local snappedPitchDeg = Easing.clamp(math.floor(rawPitchDeg + 0.5), -85.0, 85.0)
        targetPitch = math.rad(snappedPitchDeg)
    end

    local targetYaw = nil
    if yawMode == Solver.AXIS_ANGLE then
        -- Whole-degree world heading target (-180 to +180 deg)
        local rawYawDeg = math.deg(baseWorldYaw) + deltaCurveDeg
        local snappedYawDeg = math.floor(rawYawDeg + 0.5)
        targetYaw = Easing.wrapAngle(math.rad(snappedYawDeg))
    end

    local rollValue = 0.0
    if rollMode == Solver.ROLL_QUARTIC_WORLD then
        -- Round to whole degrees so inherited fractional bank offsets (e.g. 0.4 deg from a
        -- previous piece) never prevent snapping cleanly to exact 0, +/-90, or +/-180 deg!
        local snappedDeg = math.floor(math.deg(bankRad) + 0.5)
        rollValue = math.rad(snappedDeg)
    elseif rollMode == Solver.ROLL_CUBIC_RATE then
        -- Continuous deg/s: holds startRollRate when untouched, changes 1:1 with roll handle drag
        rollValue = sRollRate + deltaBankRad
    else
        -- ROLL_QUARTIC_DELTA: delta from starting bank angle
        rollValue = deltaBankRad
    end

    return {
        endGn = endGn,
        endGl = endGl,
        targetPitch = targetPitch,
        targetYaw = targetYaw,
        rollValue = rollValue,
        duration = duration,
    }
end

--- Inverse of MapHandleData: computes PC2 handle values (nSlope, nCurve, nBank, nLength)
--- that reproduce the given PlanCoFVD parameters relative to baseline and startState.
---@param target table { endGn, endGl, targetPitch, targetYaw, rollValue, duration }
---@param baseline table { slope, curve, bank, worldPitch, worldYaw }
---@param rollMode string Solver.ROLL_*
---@param startState table? { gN, gL, rollRate }
---@param pitchMode string? Solver.AXIS_FORCE | Solver.AXIS_ANGLE
---@param yawMode string? Solver.AXIS_FORCE | Solver.AXIS_ANGLE
---@return table { nSlope, nCurve, nBank, nLength }
function Gizmos.UnmapToHandleData(target, baseline, rollMode, startState, pitchMode, yawMode)
    local sGn = (startState and startState.gN) or 1.0
    local sGl = (startState and startState.gL) or 0.0
    local sRollRate = (startState and startState.rollRate) or 0.0

    local baseSlope = (baseline and baseline.slope) or 0.0
    local baseCurve = (baseline and baseline.curve) or 0.0
    local baseBank = (baseline and baseline.bank) or 0.0
    local baseWorldPitch = (baseline and baseline.worldPitch) or 0.0
    local baseWorldYaw = (baseline and baseline.worldYaw) or 0.0

    local nSlope
    if pitchMode == Solver.AXIS_ANGLE and target.targetPitch ~= nil then
        nSlope = baseSlope - (target.targetPitch - baseWorldPitch)
    else
        nSlope = baseSlope - math.rad(((target.endGn or sGn) - sGn) * Gizmos.DEG_PER_VERT_G)
    end

    local nCurve
    if yawMode == Solver.AXIS_ANGLE and target.targetYaw ~= nil then
        nCurve = baseCurve + Easing.wrapAngle(target.targetYaw - baseWorldYaw)
    else
        nCurve = baseCurve + math.rad(((target.endGl or sGl) - sGl) * Gizmos.DEG_PER_LAT_G)
    end

    local nLength = Easing.clamp((target.duration or 1.0) / Gizmos.SEC_PER_METER, 1.0, 60.0)

    local nBank = baseBank
    if rollMode == Solver.ROLL_QUARTIC_WORLD then
        nBank = target.rollValue or 0.0
    elseif rollMode == Solver.ROLL_CUBIC_RATE then
        nBank = baseBank + ((target.rollValue or sRollRate) - sRollRate)
    else
        nBank = baseBank + (target.rollValue or 0.0)
    end

    return {
        nSlope = nSlope,
        nCurve = nCurve,
        nBank = nBank,
        nLength = nLength,
    }
end

return Gizmos
