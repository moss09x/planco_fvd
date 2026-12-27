local global = _G
local math = global.math
local require = global.require

local Vec3 = require("plancofvd.math.vec3")
local Easing = require("plancofvd.math.easing")

local Solver = {}

Solver.ROLL_QUARTIC_DELTA = "quartic_delta"
Solver.ROLL_QUARTIC_WORLD = "quartic_world"
Solver.ROLL_CUBIC_RATE = "cubic_rate"

Solver.AXIS_FORCE = "force"
Solver.AXIS_ANGLE = "angle"

Solver.GRAVITY = 9.81
Solver.MIN_SPEED = 1.0
Solver.MIN_VERT_G = -3.0
Solver.MAX_VERT_G = 6.5
Solver.MIN_LAT_G = -3.0
Solver.MAX_LAT_G = 3.0

local GRAV_DIR = { x = 0, y = -1, z = 0 }

--- Evaluates roll rate (rad/s) at normalized time u in [0, 1].
--- In Quartic modes, smoothly carries any incoming continuous roll rate (startRollRate) down
--- to 0 via a cubic fade while placing the remaining roll delta on a quartic bell:
---   rollRate(0) = startRollRate, rollRate'(0) = 0
---   rollRate(1) = 0,             rollRate'(1) = 0
---   integral over [0, duration] == rollParam (exact total delta radians!)
local function evalRollRate(u, duration, rollMode, rollParam, startRollRate)
    local r0 = startRollRate or 0.0
    if rollMode == Solver.ROLL_CUBIC_RATE then
        return Easing.cubic(u, r0, rollParam or 0.0)
    else
        local fade = 1.0 - Easing.cubicStep(u)
        local remRate = ((rollParam or 0.0) / duration) - 0.5 * r0
        return r0 * fade + remRate * Easing.quarticBell(u)
    end
end

--- Computes aerodynamic + rolling friction deceleration (m/s^2) matching PC2's physics model.
local function computeDragAccel(v, gN, gL, friction)
    if not friction then
        return 0.0
    end
    local gMag = math.sqrt(gN * gN + gL * gL)
    local gMult = math.min(gMag, 1.0)
    local airResist = 0.5 * 1.225 * v * v * (friction.airResistance or 0.0)
    local dynFric = (friction.dynamicFriction or 0.0) * gMult * Solver.GRAVITY
    local mult = friction.frictionMultiplier or 1.0
    return (dynFric + airResist) * mult
end

--- Computes the vertical center-of-mass height offset (dy_CoM = y_CoM - y_mid) of a uniform
--- multi-car train of length L wrapping around a curve with total curvature kappa and vertical
--- curvature component kappaY. Bounded physically so slow lift crests (v ~ 2-4 m/s) never
--- hallucinate a full-circle speed jump, and weighted for cubic transitions.
local function computeTrainComHeightOffset(forceVec, v, trainLength)
    if trainLength == nil or trainLength < 0.5 or v < Solver.MIN_SPEED then
        return 0.0
    end
    local invV2 = Solver.GRAVITY / (v * v)
    local kx = forceVec.x * invV2
    local ky = forceVec.y * invV2
    local kz = forceVec.z * invV2
    local k = math.sqrt(kx * kx + ky * ky + kz * kz)
    if k < 1e-6 then
        return 0.0
    end
    -- Effective arc length accounts for cubic easing (parts of the train sit in gentler curvature)
    local effLen = trainLength * 0.85
    local halfAngle = 0.5 * k * effLen
    if halfAngle > 1.25 then
        halfAngle = 1.25
    end
    local factor
    if halfAngle < 1e-3 then
        factor = (effLen * effLen) / 24.0
    else
        factor = (1.0 - (math.sin(halfAngle) / halfAngle)) / (k * k)
    end
    local dyCom = ky * factor
    -- Physical speed-ratio cap: CoM height offset cannot inflate v^2 by more than ~16% (prevents
    -- slow 2 m/s lift crests from blowing up to 6 m/s while preserving full CoM correction on loops).
    local maxDy = (0.08 * v * v) / Solver.GRAVITY
    return Easing.clamp(dyCom, -maxDy, maxDy)
end

--- Converts conserved point-mass speed vPm to actual multi-car train speed at the current curve
--- using energy conservation: v_train^2 = v_pm^2 - 2 * g * dy_CoM.
local function computeTrainSpeed(vPm, forceVec, trainLength)
    if trainLength == nil or trainLength < 0.5 then
        return vPm
    end
    -- Two fixed-point iterations handle tight loops cleanly
    local v = vPm
    for _ = 1, 2 do
        local dyCom = computeTrainComHeightOffset(forceVec, v, trainLength)
        local vSq = vPm * vPm - 2.0 * Solver.GRAVITY * dyCom
        if vSq < Solver.MIN_SPEED * Solver.MIN_SPEED then
            return Solver.MIN_SPEED
        end
        v = math.sqrt(vSq)
    end
    return v
end

--- Single integration step forward by dt using 2nd-order midpoint kinematics + train CoM energy
--- + multi-car lift-crest rear-train slope blending when cresting off a lift hill.
local function stepPoint(state, gN, gL, rollRate, heartline, friction, trainLength, liftTail, dt)
    local F, R, U = state.F, state.R, state.U
    local vPm = state.pointMassSpeed

    -- Desired acceleration in G units: a/g = gL*R + gN*U + (0, -1, 0)
    local forceVec = {
        x = gL * R.x + gN * U.x + GRAV_DIR.x,
        y = gL * R.y + gN * U.y + GRAV_DIR.y,
        z = gL * R.z + gN * U.z + GRAV_DIR.z,
    }
    -- Perpendicular (normal) component of forceVec for curvature calculation
    local fDot = Vec3.dot(forceVec, F)
    local perpForce = {
        x = forceVec.x - fDot * F.x,
        y = forceVec.y - fDot * F.y,
        z = forceVec.z - fDot * F.z,
    }

    -- Check if the rear of a multi-car train is still climbing the lift hill behind the crest
    local liftFrac = 0.0
    local liftFy = 0.0
    local liftMinV = 0.0
    if liftTail ~= nil and trainLength ~= nil and trainLength >= 0.5 then
        local span = trainLength * 0.75
        local sSinceLift = (liftTail.distSinceLift or 0.0) + state.arcLength
        if sSinceLift < span then
            liftFrac = (1.0 - (sSinceLift / span)) * 0.5
            liftFy = liftTail.liftFy or 0.0
            liftMinV = liftTail.liftSpeed or 2.2
        end
    end

    -- While rear cars are on the lift hill, liftFrac models the multi-car slope directly;
    -- once clear of the lift, apply full circular-arc CoM energy correction.
    local effTrainLen = (liftFrac > 0.01) and 0.0 or trainLength
    local v = computeTrainSpeed(vPm, perpForce, effTrainLen)
    if liftFrac > 0.05 and v < liftMinV then
        v = liftMinV
        vPm = liftMinV
    end

    local hv = state.heartSpeed
    if state.t < 1e-6 or hv < Solver.MIN_SPEED then
        hv = v
    elseif effTrainLen ~= nil and effTrainLen >= 0.5 and state.speed >= Solver.MIN_SPEED then
        -- Scale previous heartline/spine ratio smoothly with current CoM-adjusted train speed
        hv = math.max(Solver.MIN_SPEED, v * (state.heartSpeed / state.speed))
    end

    local vertAccel = -Vec3.dot(forceVec, U) * Solver.GRAVITY
    local latAccel = -Vec3.dot(forceVec, R) * Solver.GRAVITY
    local effFyStart = F.y * (1.0 - liftFrac) + liftFy * liftFrac
    local frwAccelStart = -effFyStart * Solver.GRAVITY - computeDragAccel(v, gN, gL, friction)

    -- Midpoint speed estimate for accurate turning curvature and trapezoidal displacement
    local vPmMid = math.max(Solver.MIN_SPEED, vPm + 0.5 * frwAccelStart * dt)
    if liftFrac > 0.05 and vPmMid < liftMinV then
        vPmMid = liftMinV
    end
    local vMid = computeTrainSpeed(vPmMid, perpForce, effTrainLen)
    local hvMid = math.max(Solver.MIN_SPEED, hv + (vMid - v))

    -- Pitch & yaw angular increments over dt
    local pitchAngle = (vertAccel / hvMid) * dt
    local yawAngle = (-latAccel / hvMid) * dt

    -- Rotate frame: yaw around U, then pitch around R (matches FVD++ / KexEdit / ProTrack)
    local newF = Vec3.rotateAxis(F, U, yawAngle)
    local newR = Vec3.rotateAxis(R, U, yawAngle)
    newF = Vec3.rotateAxis(newF, newR, pitchAngle)
    newF, newR, _ = Vec3.orthonormalize(newF, newR)
    local newU = Vec3.cross(newF, newR)

    -- Advance heartline position using midpoint train speed & trapezoidal tangent average,
    -- accounting for heartline pivot displacement as U rotates.
    local halfStep = vMid * 0.5 * dt
    local newHeartPos = {
        x = state.heartPos.x + (F.x + newF.x) * halfStep + (newU.x - U.x) * heartline,
        y = state.heartPos.y + (F.y + newF.y) * halfStep + (newU.y - U.y) * heartline,
        z = state.heartPos.z + (F.z + newF.z) * halfStep + (newU.z - U.z) * heartline,
    }

    local stepVec = Vec3.sub(newHeartPos, state.heartPos)
    local dist = Vec3.len(stepVec)

    -- Apply roll around newF
    local rollAngle = rollRate * dt
    local rolledR = Vec3.rotateAxis(newR, newF, rollAngle)
    local finalF, finalR, finalU = Vec3.orthonormalize(newF, rolledR)

    local nextHeartSpeed = dist / dt
    if nextHeartSpeed < Solver.MIN_SPEED then
        nextHeartSpeed = vMid
    end

    -- Midpoint point-mass velocity update using lift-blended forward slope and midpoint aerodynamic drag
    local midFy = 0.5 * (F.y + newF.y)
    local effFyMid = midFy * (1.0 - liftFrac) + liftFy * liftFrac
    local frwAccelMid = -effFyMid * Solver.GRAVITY - computeDragAccel(vMid, gN, gL, friction)
    local nextVPm = vPm + frwAccelMid * dt
    local stalled = false
    if liftFrac > 0.05 and nextVPm < liftMinV then
        nextVPm = liftMinV
    elseif nextVPm < Solver.MIN_SPEED then
        nextVPm = Solver.MIN_SPEED
        stalled = true
    end
    local nextSpeed = computeTrainSpeed(nextVPm, perpForce, effTrainLen)

    local spinePos = Vec3.sub(newHeartPos, Vec3.scale(finalU, heartline))
    local spineStep = Vec3.len(Vec3.sub(spinePos, state.spinePos))

    return {
        t = state.t + dt,
        spinePos = spinePos,
        heartPos = newHeartPos,
        F = finalF,
        R = finalR,
        U = finalU,
        speed = nextSpeed,
        pointMassSpeed = nextVPm,
        heartSpeed = nextHeartSpeed,
        gN = gN,
        gL = gL,
        rollRate = rollRate,
        arcLength = state.arcLength + spineStep,
        stalled = state.stalled or stalled,
    }
end

--- Evaluates a force curve over u in [0, 1].
--- In Force mode (bellAmp == 0): standard cubic ease from gStart -> gEnd.
--- In Angle mode (bellAmp ~= 0): cubic ease from gStart -> gEq (straight-line equilibrium at target angle)
--- plus a smooth zero-endpoint quartic bell (bellAmp * 30 u^2 (1-u)^2), so the section smoothly catches
--- any incoming G-force, hits the exact target angle, AND exits cleanly at equilibrium (ZERO sine-wave oscillation!).
local function evalForceCurve(u, gStart, gEnd, bellAmp)
    local base = Easing.cubic(u, gStart, gEnd)
    if bellAmp == nil or bellAmp == 0.0 then
        return base
    end
    return base + bellAmp * Easing.quarticBell(u)
end

--- Runs a single forward integration pass with explicit endGn, endGl, optional bell amplitudes,
--- and rollMode/rollParam.
local function runPass(params, rollMode, rollParam, dt, collectSamples, overrideEndGn, overrideEndGl, gnBell, glBell)
    local duration = math.max(params.duration or 1.0, 0.05)
    local heartline = params.heartline or 0.0
    local startF, startR, startU = Vec3.orthonormalize(params.startF, params.startR)
    local startSpine = params.startPos or Vec3.new(0, 0, 0)
    local startHeart = Vec3.add(startSpine, Vec3.scale(startU, heartline))
    local startSpeed = math.max(params.startSpeed or 15.0, Solver.MIN_SPEED)
    local startVPm = math.max(params.startPointMassSpeed or startSpeed, Solver.MIN_SPEED)
    local trainLength = params.trainLength or 0.0
    local liftTail = params.liftTail

    local startGn = params.startGn or 1.0
    local endGn = (overrideEndGn ~= nil) and overrideEndGn or (params.endGn or 1.0)
    local startGl = params.startGl or 0.0
    local endGl = (overrideEndGl ~= nil) and overrideEndGl or (params.endGl or 0.0)
    local startRollRate = params.startRollRate or 0.0
    local friction = params.friction

    local numSteps = math.max(1, math.floor((duration / dt) + 0.5))
    local stepDt = duration / numSteps

    local initRollRate = evalRollRate(0.0, duration, rollMode, rollParam, startRollRate)

    local state = {
        t = 0.0,
        spinePos = startSpine,
        heartPos = startHeart,
        F = startF,
        R = startR,
        U = startU,
        speed = startSpeed,
        pointMassSpeed = startVPm,
        heartSpeed = startSpeed,
        gN = startGn,
        gL = startGl,
        rollRate = initRollRate,
        arcLength = 0.0,
        stalled = false,
    }

    local samples = collectSamples and { state } or nil

    for i = 1, numSteps do
        -- Midpoint evaluation of eased curves for second-order accuracy
        local uMid = (i - 0.5) / numSteps
        local gN = evalForceCurve(uMid, startGn, endGn, gnBell)
        local gL = evalForceCurve(uMid, startGl, endGl, glBell)
        local rollRate = evalRollRate(uMid, duration, rollMode, rollParam, startRollRate)

        state = stepPoint(state, gN, gL, rollRate, heartline, friction, trainLength, liftTail, stepDt)

        if i == numSteps then
            -- Snap exact endpoint metadata
            state.t = duration
            state.gN = endGn
            state.gL = endGl
            state.rollRate = evalRollRate(1.0, duration, rollMode, rollParam, startRollRate)
        end

        if collectSamples then
            samples[#samples + 1] = state
        end
    end

    return state, samples
end

--- Generic bounded 1D secant solver for Target Pitch (solving endGn) and Target Yaw (solving endGl).
--- Seeds with a fast 5-point coarse scan on the first pass so steep incoming G-forces can never
--- trap the solver on the wrong side of a vertical loop, then converges via secant to <0.01 deg.
local function solveScalar1D(evalErrFn, xInit, lo, hi, probeDelta, maxStep, maxIter, doGridSeed)
    local x = Easing.clamp(xInit, lo, hi)
    local bestX = x
    local bestAbsErr = 1e9

    if doGridSeed then
        local gridN = 8
        for g = 0, gridN do
            local gx = lo + (hi - lo) * (g / gridN)
            local gErr = evalErrFn(gx, true)
            if gErr ~= nil and math.abs(gErr) < bestAbsErr then
                bestAbsErr = math.abs(gErr)
                bestX = gx
            end
        end
        -- Also evaluate xInit itself
        local initErr = evalErrFn(x, true)
        if initErr ~= nil and math.abs(initErr) < bestAbsErr then
            bestAbsErr = math.abs(initErr)
            bestX = x
        end
        x = bestX
    end

    local prevX, prevErr = nil, nil

    for _ = 1, maxIter do
        local err = evalErrFn(x)
        if err == nil then
            break
        end
        local absErr = math.abs(err)
        if absErr < bestAbsErr then
            bestAbsErr = absErr
            bestX = x
        end
        if absErr < 0.0001 then
            break
        end

        local step
        if prevX ~= nil and math.abs(x - prevX) > 1e-6 then
            local slope = (err - prevErr) / (x - prevX)
            if math.abs(slope) > 1e-4 then
                step = Easing.clamp(-err / slope, -maxStep, maxStep)
            else
                step = 0.0
            end
        else
            -- First iteration: small probe step to discover exact sign & sensitivity
            local probeX = Easing.clamp(x + probeDelta, lo, hi)
            if math.abs(probeX - x) < 1e-5 then
                probeX = Easing.clamp(x - probeDelta, lo, hi)
            end
            local probeErr = evalErrFn(probeX)
            if probeErr ~= nil and math.abs(probeX - x) > 1e-6 then
                local slope = (probeErr - err) / (probeX - x)
                if math.abs(slope) > 1e-4 then
                    step = Easing.clamp(-err / slope, -maxStep, maxStep)
                else
                    step = 0.0
                end
            else
                step = 0.0
            end
        end

        prevX, prevErr = x, err
        local nextX = Easing.clamp(x + step, lo, hi)
        if math.abs(nextX - x) < 1e-6 then
            break
        end
        x = nextX
    end

    return bestX
end

--- Integrates an FVD section according to params.
--- Supports ROLL_QUARTIC_DELTA, ROLL_QUARTIC_WORLD, and ROLL_CUBIC_RATE,
--- plus optional AXIS_ANGLE target solving for Pitch (targetPitch) and Yaw (targetYaw).
function Solver.Integrate(params)
    local rollMode = params.rollMode or Solver.ROLL_QUARTIC_DELTA
    local rollValue = params.rollValue or 0.0
    local pitchMode = params.pitchMode or Solver.AXIS_FORCE
    local yawMode = params.yawMode or Solver.AXIS_FORCE
    local dt = params.dt or 0.01
    local coarseDt = math.max(dt * 2.0, 0.02)

    local effectiveRollMode = rollMode
    local effectiveRollParam = rollValue
    local solvedEndGn = params.endGn or 1.0
    local solvedEndGl = params.endGl or 0.0
    local gnBell = 0.0
    local glBell = 0.0
    local displayTargetWR = nil

    local solvePitch = (pitchMode == Solver.AXIS_ANGLE and params.targetPitch ~= nil)
    local solveYaw = (yawMode == Solver.AXIS_ANGLE and params.targetYaw ~= nil)
    local solveRoll = (rollMode == Solver.ROLL_QUARTIC_WORLD)

    -- In Angle modes, end cleanly at straight-line gravity equilibrium (zero curvature at exit!)
    -- and solve for a smooth zero-endpoint quartic bell amplitude (gnBell / glBell).
    -- This guarantees seamless continuity from ANY incoming force AND eliminates sine-wave oscillation!
    local gnBellLo, gnBellHi = -4.0, 4.0
    local glBellLo, glBellHi = -2.5, 2.5
    if solvePitch then
        local endRollEst = (rollMode == Solver.ROLL_QUARTIC_WORLD) and rollValue or 0.0
        solvedEndGn = math.cos(params.targetPitch) * math.cos(endRollEst)
        local midBaseGn = 0.5 * ((params.startGn or 1.0) + solvedEndGn)
        -- Peak of quarticBell(0.5) is 1.875, so keep peak midBaseGn + 1.875*bell within [MIN_VERT_G, MAX_VERT_G]
        gnBellLo = (Solver.MIN_VERT_G - midBaseGn) / 1.875
        gnBellHi = (Solver.MAX_VERT_G - midBaseGn) / 1.875
        if gnBellLo > gnBellHi then gnBellLo, gnBellHi = -2.0, 2.0 end
    end
    if solveYaw then
        solvedEndGl = 0.0
        local midBaseGl = 0.5 * (params.startGl or 0.0)
        glBellLo = (Solver.MIN_LAT_G - midBaseGl) / 1.875
        glBellHi = (Solver.MAX_LAT_G - midBaseGl) / 1.875
        if glBellLo > glBellHi then glBellLo, glBellHi = -1.5, 1.5 end
    end

    -- Prepare World Roll initial branch & vertical-pole detection
    local rollSetup = nil
    if solveRoll then
        effectiveRollMode = Solver.ROLL_QUARTIC_DELTA
        local startF, startR, startU = Vec3.orthonormalize(params.startF, params.startR)
        local rawStartWorldRoll = Vec3.worldRoll(startF, startR, startU)
        if rawStartWorldRoll == nil then
            effectiveRollParam = rollValue - (params.baseBank or 0.0)
            solveRoll = false
        else
            local startWorldRoll = rawStartWorldRoll
            if params.baseBank ~= nil then
                local twoPi = 2.0 * math.pi
                local turns = math.floor(((params.baseBank - startWorldRoll) / twoPi) + 0.5)
                startWorldRoll = startWorldRoll + turns * twoPi
            end
            local x0 = rollValue - startWorldRoll
            local targetWR = rollValue
            local poleFlipped = false
            -- Only run vertical-pole flip check when pitch isn't explicitly constrained away from vertical
            local zeroEnd, zeroSamples = runPass(params, Solver.ROLL_QUARTIC_DELTA, 0.0, coarseDt, true, solvedEndGn, solvedEndGl, gnBell, glBell)
            local maxAbsFy = 0.0
            for i = 1, #zeroSamples do
                local afy = math.abs(zeroSamples[i].F.y)
                if afy > maxAbsFy then maxAbsFy = afy end
            end
            local endWR0 = Vec3.worldRoll(zeroEnd.F, zeroEnd.R, zeroEnd.U)
            if not solvePitch and maxAbsFy > 0.94 and (endWR0 == nil or math.abs(Easing.wrapAngle(startWorldRoll - endWR0)) > math.rad(110.0)) then
                poleFlipped = true
                targetWR = rollValue + math.pi
            end
            displayTargetWR = Easing.wrapAngle(targetWR)
            local skipRoll = poleFlipped and math.abs(x0) < math.rad(0.5) and math.abs(params.startRollRate or 0.0) < math.rad(1.0)
            if skipRoll then
                effectiveRollParam = 0.0
                solveRoll = false
            else
                effectiveRollParam = x0
                rollSetup = {
                    x0 = x0,
                    targetWR = targetWR,
                    maxCorrection = math.rad(145.0),
                }
            end
        end
    end

    local function runWorldRollSolve(stepDt, maxIter, polishOnly)
        if not solveRoll or rollSetup == nil then
            return
        end
        local x0 = rollSetup.x0
        local targetWR = rollSetup.targetWR
        local maxCorrection = rollSetup.maxCorrection

        if polishOnly then
            local bestX = effectiveRollParam
            for _ = 1, maxIter do
                local endSt = runPass(params, Solver.ROLL_QUARTIC_DELTA, bestX, stepDt, false, solvedEndGn, solvedEndGl, gnBell, glBell)
                local endAbsFy = math.abs(endSt.F.y)
                if endAbsFy > 0.97 then break end
                local endWR = Vec3.worldRoll(endSt.F, endSt.R, endSt.U)
                if endWR == nil then break end
                local err = Easing.wrapAngle(targetWR - endWR)
                if math.abs(err) < 0.0001 then break end
                local polishStep = Easing.clamp(err, -math.rad(5.0), math.rad(5.0))
                bestX = Easing.clamp(bestX + polishStep, x0 - maxCorrection, x0 + maxCorrection)
            end
            effectiveRollParam = bestX
            return
        end

        local prevX, prevErr = nil, nil
        local x = effectiveRollParam
        local bestX = x
        local bestAbsErr = 1e9

        for _ = 1, maxIter do
            local endSt = runPass(params, Solver.ROLL_QUARTIC_DELTA, x, stepDt, false, solvedEndGn, solvedEndGl, gnBell, glBell)
            local endAbsFy = math.abs(endSt.F.y)
            if endAbsFy > 0.96 then break end
            local endWR = Vec3.worldRoll(endSt.F, endSt.R, endSt.U)
            if endWR == nil then break end
            local err = Easing.wrapAngle(targetWR - endWR)
            local absErr = math.abs(err)
            if absErr < bestAbsErr then
                bestAbsErr = absErr
                bestX = x
            end
            if absErr < 0.0003 then break end

            local poleWeight = 1.0 - Easing.cubicStep((endAbsFy - 0.88) / 0.08)
            local step
            if prevX ~= nil and math.abs(x - prevX) > 1e-5 then
                local slope = (err - prevErr) / (x - prevX)
                if slope < -0.25 and slope > -4.0 then
                    step = Easing.clamp(-err / slope, -math.rad(45.0), math.rad(45.0))
                else
                    step = Easing.clamp(err * 0.7, -math.rad(35.0), math.rad(35.0))
                end
            else
                step = Easing.clamp(err, -math.rad(45.0), math.rad(45.0))
            end
            step = step * poleWeight

            prevX, prevErr = x, err
            x = Easing.clamp(x + step, x0 - maxCorrection, x0 + maxCorrection)
            if math.abs(step) < 1e-5 then break end
        end

        effectiveRollParam = bestX
    end

    local function runPitchSolve(stepDt, maxIter, doSeed)
        if not solvePitch then return end
        local targetP = params.targetPitch
        local startF0 = Vec3.normalize(params.startF)
        gnBell = solveScalar1D(
            function(candBell, isSeeding)
                local endSt = runPass(params, effectiveRollMode, effectiveRollParam, stepDt, false, solvedEndGn, solvedEndGl, candBell, glBell)
                -- During grid seeding, avoid picking an over-the-top backward loop branch when leveling out
                if isSeeding and Vec3.dot(endSt.F, startF0) < -0.2 then
                    return nil
                end
                return targetP - Vec3.worldPitch(endSt.F)
            end,
            gnBell,
            gnBellLo,
            gnBellHi,
            0.15,
            2.0,
            maxIter,
            doSeed
        )
    end

    local function runYawSolve(stepDt, maxIter, doSeed)
        if not solveYaw then return end
        local targetY = params.targetYaw
        glBell = solveScalar1D(
            function(candBell)
                local endSt = runPass(params, effectiveRollMode, effectiveRollParam, stepDt, false, solvedEndGn, solvedEndGl, gnBell, candBell)
                local endY = Vec3.worldYaw(endSt.F)
                if endY == nil then return nil end
                return Easing.wrapAngle(targetY - endY)
            end,
            glBell,
            glBellLo,
            glBellHi,
            0.12,
            1.2,
            maxIter,
            doSeed
        )
    end

    -- Coarse coupled alternating passes (handles Pitch + Yaw + World Roll simultaneously!)
    local numOuter = ((solvePitch or solveYaw) and solveRoll) and 6 or ((solvePitch and solveYaw) and 4 or 1)
    for passIdx = 1, numOuter do
        local rollIters = (passIdx == 1) and 16 or 8
        local axisIters = (passIdx == 1) and 12 or 6
        local doSeed = (passIdx == 1)
        runPitchSolve(coarseDt, axisIters, doSeed)
        runYawSolve(coarseDt, axisIters, doSeed)
        runWorldRollSolve(coarseDt, rollIters, false)
    end

    -- Coupled Newton polish when 2 or 3 axes are constrained simultaneously (quadratic convergence to <0.005 deg!)
    local activeCount = (solvePitch and 1 or 0) + (solveYaw and 1 or 0) + (solveRoll and 1 or 0)
    if activeCount >= 2 then
        local function evalResidual(gb, lb, rp, stepDt)
            local st = runPass(params, effectiveRollMode, rp, stepDt, false, solvedEndGn, solvedEndGl, gb, lb)
            local res = {}
            if solvePitch then
                res[#res + 1] = params.targetPitch - Vec3.worldPitch(st.F)
            end
            if solveYaw then
                local wy = Vec3.worldYaw(st.F)
                if wy == nil then return nil end
                res[#res + 1] = Easing.wrapAngle(params.targetYaw - wy)
            end
            if solveRoll then
                local wr = Vec3.worldRoll(st.F, st.R, st.U)
                if wr == nil then return nil end
                res[#res + 1] = Easing.wrapAngle(rollSetup.targetWR - wr)
            end
            return res
        end

        local function solveLinear(A, b)
            local n = #b
            local M = {}
            for i = 1, n do
                M[i] = {}
                for j = 1, n do M[i][j] = A[i][j] end
                M[i][n + 1] = b[i]
            end
            for col = 1, n do
                local piv = col
                for r = col + 1, n do
                    if math.abs(M[r][col]) > math.abs(M[piv][col]) then piv = r end
                end
                if math.abs(M[piv][col]) < 1e-8 then return nil end
                if piv ~= col then M[col], M[piv] = M[piv], M[col] end
                local inv = 1.0 / M[col][col]
                for r = col + 1, n do
                    local f = M[r][col] * inv
                    for j = col, n + 1 do
                        M[r][j] = M[r][j] - f * M[col][j]
                    end
                end
            end
            local sol = {}
            for i = n, 1, -1 do
                local s = M[i][n + 1]
                for j = i + 1, n do s = s - M[i][j] * sol[j] end
                sol[i] = s / M[i][i]
            end
            return sol
        end

        for _ = 1, 4 do
            local r0 = evalResidual(gnBell, glBell, effectiveRollParam, dt)
            if r0 == nil then break end
            local maxErr = 0.0
            for i = 1, #r0 do
                if math.abs(r0[i]) > maxErr then maxErr = math.abs(r0[i]) end
            end
            if maxErr < 0.0001 then break end

            local n = #r0
            local J = {}
            for i = 1, n do J[i] = {} end
            local col = 0
            local epsB = 0.02
            local epsR = 0.01

            if solvePitch then
                col = col + 1
                local rp = evalResidual(gnBell + epsB, glBell, effectiveRollParam, dt)
                if rp == nil then break end
                for i = 1, n do J[i][col] = (rp[i] - r0[i]) / epsB end
            end
            if solveYaw then
                col = col + 1
                local ry = evalResidual(gnBell, glBell + epsB, effectiveRollParam, dt)
                if ry == nil then break end
                for i = 1, n do J[i][col] = (ry[i] - r0[i]) / epsB end
            end
            if solveRoll then
                col = col + 1
                local rr = evalResidual(gnBell, glBell, effectiveRollParam + epsR, dt)
                if rr == nil then break end
                for i = 1, n do J[i][col] = (rr[i] - r0[i]) / epsR end
            end

            local negR = {}
            for i = 1, n do negR[i] = -r0[i] end
            local delta = solveLinear(J, negR)
            if delta == nil then break end

            local idx = 0
            if solvePitch then
                idx = idx + 1
                gnBell = Easing.clamp(gnBell + Easing.clamp(delta[idx], -1.2, 1.2), gnBellLo, gnBellHi)
            end
            if solveYaw then
                idx = idx + 1
                glBell = Easing.clamp(glBell + Easing.clamp(delta[idx], -0.8, 0.8), glBellLo, glBellHi)
            end
            if solveRoll then
                idx = idx + 1
                local rStep = Easing.clamp(delta[idx], -math.rad(25.0), math.rad(25.0))
                effectiveRollParam = Easing.clamp(effectiveRollParam + rStep, rollSetup.x0 - rollSetup.maxCorrection, rollSetup.x0 + rollSetup.maxCorrection)
            end
        end
    else
        if solvePitch then runPitchSolve(dt, 4, false) end
        if solveYaw then runYawSolve(dt, 4, false) end
        if solveRoll then runWorldRollSolve(dt, 4, true) end
    end

    local endState, samples = runPass(params, effectiveRollMode, effectiveRollParam, dt, true, solvedEndGn, solvedEndGl, gnBell, glBell)

    return {
        samples = samples,
        endState = {
            spinePos = endState.spinePos,
            F = endState.F,
            R = endState.R,
            U = endState.U,
            speed = endState.speed,
            pointMassSpeed = endState.pointMassSpeed,
            gN = endState.gN,
            gL = endState.gL,
            rollRate = endState.rollRate,
            totalLength = endState.arcLength,
            worldRoll = Vec3.worldRoll(endState.F, endState.R, endState.U),
            worldPitch = Vec3.worldPitch(endState.F),
            worldYaw = Vec3.worldYaw(endState.F),
            targetWorldRoll = displayTargetWR,
            solvedRollDelta = (rollMode == Solver.ROLL_QUARTIC_WORLD) and effectiveRollParam or nil,
        },
        stalled = endState.stalled,
    }
end

return Solver
