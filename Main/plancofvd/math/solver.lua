local global = _G
local math = global.math
local require = global.require

local Vec3 = require("plancofvd.math.vec3")
local Easing = require("plancofvd.math.easing")

local Solver = {}

Solver.ROLL_QUARTIC_DELTA = "quartic_delta"
Solver.ROLL_QUARTIC_WORLD = "quartic_world"
Solver.ROLL_CUBIC_RATE = "cubic_rate"

Solver.GRAVITY = 9.81
Solver.MIN_SPEED = 1.0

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

    -- Apply pure quaternion roll around newF (preserves clean natural FVD roll geometry!)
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

--- Runs a single forward integration pass with a fixed rollParam.
local function runPass(params, rollMode, rollParam, dt, collectSamples)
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
    local endGn = params.endGn or 1.0
    local startGl = params.startGl or 0.0
    local endGl = params.endGl or 0.0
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
    local maxAbsFy = math.abs(startF.y)

    for i = 1, numSteps do
        -- Midpoint evaluation of eased curves for second-order accuracy
        local uMid = (i - 0.5) / numSteps
        local gN = Easing.cubic(uMid, startGn, endGn)
        local gL = Easing.cubic(uMid, startGl, endGl)
        local rollRate = evalRollRate(uMid, duration, rollMode, rollParam, startRollRate)

        state = stepPoint(state, gN, gL, rollRate, heartline, friction, trainLength, liftTail, stepDt)
        local afy = math.abs(state.F.y)
        if afy > maxAbsFy then
            maxAbsFy = afy
        end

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

    return state, samples, maxAbsFy
end

--- Integrates an FVD section according to params.
--- Supports ROLL_QUARTIC_DELTA, ROLL_QUARTIC_WORLD, and ROLL_CUBIC_RATE.
function Solver.Integrate(params)
    local rollMode = params.rollMode or Solver.ROLL_QUARTIC_DELTA
    local rollValue = params.rollValue or 0.0
    local dt = params.dt or 0.01

    local effectiveRollMode = rollMode
    local effectiveRollParam = rollValue
    local displayTargetWR = nil

    if rollMode == Solver.ROLL_QUARTIC_WORLD then
        effectiveRollMode = Solver.ROLL_QUARTIC_DELTA
        local coarseDt = math.max(dt * 2.0, 0.02)
        local duration = math.max(params.duration or 1.0, 0.05)

        local x0
        local targetRollVal
        local skipToNatural = false

        if params.rollRelativeToNatural then
            -- Natural zero-extra-roll baseline (matches Cubic 0 deg/s when startRollRate == 0,
            -- or smooth cubic fade to 0 deg/s with zero reversal when catching a Cubic roll!).
            local naturalX = 0.5 * (params.startRollRate or 0.0) * duration
            local natEnd = runPass(params, Solver.ROLL_QUARTIC_DELTA, naturalX, coarseDt, false)
            local natWR = Vec3.worldRoll(natEnd.F, natEnd.R, natEnd.U)

            if natWR == nil then
                -- Dead-vertical endpoint (worldRoll undefined): keep natural zero-roll!
                effectiveRollParam = naturalX
                displayTargetWR = nil
                skipToNatural = true
            else
                -- Snap target World Roll to the nearest whole degree (even when untouched!) so
                -- every new piece starts on a clean whole number (e.g. 76.0 deg) while staying
                -- virtually identical (<0.5 deg) to pure zero-roll Cubic 0 deg/s, making it effortless
                -- to dial exact 0.0, 40.0, 90.0, or 180.0 deg!
                targetRollVal = math.rad(math.floor(math.deg(natWR + rollValue) + 0.5))
                x0 = naturalX + (targetRollVal - natWR)
            end
        else
            -- Direct absolute World Roll mode: align startWorldRoll to baseBank branch so
            -- -180 rolls left and +180 rolls right; fall back to delta on dead-vertical starts.
            local startF, startR, startU = Vec3.orthonormalize(params.startF, params.startR)
            local rawStartWorldRoll = Vec3.worldRoll(startF, startR, startU)
            if rawStartWorldRoll == nil then
                effectiveRollParam = rollValue - (params.baseBank or 0.0)
                skipToNatural = true
            else
                local startWorldRoll = rawStartWorldRoll
                if params.baseBank ~= nil then
                    local twoPi = 2.0 * math.pi
                    local turns = math.floor(((params.baseBank - startWorldRoll) / twoPi) + 0.5)
                    startWorldRoll = startWorldRoll + turns * twoPi
                end
                x0 = rollValue - startWorldRoll
                targetRollVal = rollValue
            end
        end

        if not skipToNatural then
            -- Evaluate pure quaternion baseline at x0.
            -- Away from the vertical poles (baseMaxFy <= 0.78) OR when precession is modest
            -- (|rawErr0| <= 25 deg, e.g. steep upright banked climbs), clearW == 1.0 and the
            -- secant solver converges dead-on (<0.01 deg) to exact target worldRoll.
            -- Near vertical poles with large holonomy divergence (|rawErr0| > 25 deg) or near
            -- the +/-180 deg branch cut, clearW smoothly fades to 0.0 (pure quaternion roll)
            -- with ZERO hard thresholds, ZERO branch-cut jumps, and ZERO holonomy fold snaps!
            local baseEnd, _, baseMaxFy = runPass(params, Solver.ROLL_QUARTIC_DELTA, x0, coarseDt, false)
            local baseWR = Vec3.worldRoll(baseEnd.F, baseEnd.R, baseEnd.U)

            local bestX = x0
            if baseWR ~= nil then
                local rawErr0 = Easing.wrapAngle(targetRollVal - baseWR)
                local absErr0 = math.abs(rawErr0)
                local nearPole = Easing.cubicStep((baseMaxFy - 0.78) / 0.12)
                local bigDivergence = Easing.cubicStep((absErr0 - math.rad(25.0)) / math.rad(25.0))
                local deepPole = Easing.cubicStep((baseMaxFy - 0.86) / 0.06)
                local antiCut = 1.0 - Easing.cubicStep((absErr0 - math.rad(115.0)) / math.rad(50.0))
                local clearW = (1.0 - nearPole * bigDivergence) * (1.0 - deepPole) * antiCut
                if clearW > 1e-4 then
                    local targetWR = baseWR + rawErr0 * clearW
                    local maxCorrection = math.rad(140.0) * clearW
                    local prevX, prevErr = nil, nil
                    local x = x0
                    local bestAbsErr = 1e9

                    for _ = 1, 14 do
                        local endSt, _, mFy = runPass(params, Solver.ROLL_QUARTIC_DELTA, x, coarseDt, false)
                        if mFy > 0.96 then
                            break
                        end
                        local endWR = Vec3.worldRoll(endSt.F, endSt.R, endSt.U)
                        if endWR == nil then
                            break
                        end
                        local err = Easing.wrapAngle(targetWR - endWR)
                        local absErr = math.abs(err)
                        if absErr < bestAbsErr then
                            bestAbsErr = absErr
                            bestX = x
                        end
                        if absErr < 0.0003 then
                            break
                        end

                        local step
                        if prevX ~= nil and math.abs(x - prevX) > 1e-5 then
                            local slope = (err - prevErr) / (x - prevX)
                            if slope < -0.25 and slope > -4.0 then
                                step = Easing.clamp(-err / slope, -math.rad(40.0), math.rad(40.0))
                            else
                                step = Easing.clamp(err * 0.6, -math.rad(30.0), math.rad(30.0))
                            end
                        else
                            step = Easing.clamp(err * 0.8, -math.rad(40.0), math.rad(40.0))
                        end

                        prevX, prevErr = x, err
                        local nextX = Easing.clamp(x + step, x0 - maxCorrection, x0 + maxCorrection)
                        if math.abs(nextX - x) < 1e-5 then
                            break
                        end
                        x = nextX
                    end

                    -- 4 quick fine-dt polishing steps so final high-res integration lands within <0.01 deg
                    for _ = 1, 4 do
                        local endSt, _, mFy = runPass(params, Solver.ROLL_QUARTIC_DELTA, bestX, dt, false)
                        if mFy > 0.96 then break end
                        local endWR = Vec3.worldRoll(endSt.F, endSt.R, endSt.U)
                        if endWR == nil then break end
                        local err = Easing.wrapAngle(targetWR - endWR)
                        if math.abs(err) < 0.0001 then break end
                        local polishStep = Easing.clamp(err, -math.rad(5.0), math.rad(5.0))
                        bestX = Easing.clamp(bestX + polishStep, x0 - maxCorrection, x0 + maxCorrection)
                    end

                    displayTargetWR = Easing.wrapAngle(targetWR)
                else
                    displayTargetWR = baseWR
                end
            end

            effectiveRollParam = bestX
        end
    end

    local endState, samples = runPass(params, effectiveRollMode, effectiveRollParam, dt, true)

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
            targetWorldRoll = displayTargetWR,
            solvedRollDelta = (rollMode == Solver.ROLL_QUARTIC_WORLD) and effectiveRollParam or nil,
        },
        stalled = endState.stalled,
    }
end

return Solver
