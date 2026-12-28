package.path = "Main/?.lua;" .. package.path

local Vec3 = require("plancofvd.math.vec3")
local Easing = require("plancofvd.math.easing")
local Solver = require("plancofvd.math.solver")
local Sampler = require("plancofvd.math.sampler")

local passed = 0
local failed = 0

local function assertNear(actual, expected, tol, label)
    if math.abs(actual - expected) <= tol then
        passed = passed + 1
    else
        failed = failed + 1
        print(string.format("FAIL [%s]: expected %.6f, got %.6f (tol %.6f)", label, expected, actual, tol))
    end
end

local function assertTrue(cond, label)
    if cond then
        passed = passed + 1
    else
        failed = failed + 1
        print("FAIL [" .. label .. "]")
    end
end

-- 1. Easing tests
assertNear(Easing.cubic(0.0, 1.0, 4.0), 1.0, 1e-9, "cubic start")
assertNear(Easing.cubic(0.5, 1.0, 4.0), 2.5, 1e-9, "cubic mid")
assertNear(Easing.cubic(1.0, 1.0, 4.0), 4.0, 1e-9, "cubic end")
assertNear(Easing.quarticBell(0.0), 0.0, 1e-9, "quartic bell start")
assertNear(Easing.quarticBell(1.0), 0.0, 1e-9, "quartic bell end")
assertNear(Easing.quarticBell(0.5), 1.875, 1e-9, "quartic bell peak")

-- Verify numerical integral of quarticBell is 1.0
local sum = 0
local N = 1000
for i = 1, N do
    sum = sum + Easing.quarticBell((i - 0.5) / N) / N
end
assertNear(sum, 1.0, 1e-5, "quartic bell integral")

-- 2. Straight level 1.0G track
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 20.0,
        startGn = 1.0,
        endGn = 1.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 2.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
    })
    assertNear(res.endState.spinePos.x, 0.0, 1e-4, "straight X")
    assertNear(res.endState.spinePos.y, 10.0, 1e-4, "straight Y")
    assertNear(res.endState.spinePos.z, 40.0, 1e-3, "straight Z")
    assertNear(res.endState.speed, 20.0, 1e-4, "straight speed")
end

-- 3. 0.0G airtime parabola: y(t) = y0 - 0.5 * g * t^2
do
    local t = 1.5
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 30, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 25.0,
        startGn = 0.0,
        endGn = 0.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = t,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 0.0,
        dt = 0.005,
    })
    local expectedY = 30.0 - 0.5 * 9.81 * t * t
    assertNear(res.endState.spinePos.y, expectedY, 0.15, "0G parabola Y")
    assertNear(res.endState.spinePos.x, 0.0, 1e-3, "0G parabola X")
    -- Energy conservation: 0.5*v^2 + g*y == const
    local e0 = 0.5 * 25.0 * 25.0 + 9.81 * 30.0
    local e1 = 0.5 * res.endState.speed * res.endState.speed + 9.81 * res.endState.spinePos.y
    assertNear(e1, e0, 3.0, "0G energy conservation")
end

-- 4. 3.5G pullout curves upward and conserves energy
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 5, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 30.0,
        startGn = 1.0,
        endGn = 3.5,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
    })
    assertTrue(res.endState.spinePos.y > 10.0, "3.5G pullout rises")
    assertTrue(res.endState.F.y > 0.3, "3.5G pullout pitches up")
    assertNear(res.endState.spinePos.x, 0.0, 1e-3, "3.5G pullout no lateral drift")
end

-- 5. Quartic Delta Roll (+90 deg) on straight track
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 20.0,
        startGn = 1.0,
        endGn = 1.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = math.rad(90.0),
        heartline = 1.1,
    })
    assertNear(res.endState.rollRate, 0.0, 1e-6, "quartic delta ends at 0 roll rate")
    assertNear(res.samples[1].rollRate, 0.0, 1e-6, "quartic delta starts at 0 roll rate")
end

-- 6. Quartic World Roll: start banked at 65 deg, pull 3.0G, land at 0 deg upright!
do
    local bank = math.rad(65.0)
    local startF = Vec3.new(0, 0, 1)
    local startR = Vec3.rotateAxis(Vec3.new(1, 0, 0), startF, bank)
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0),
        startF = startF,
        startR = startR,
        startSpeed = 28.0,
        startGn = 2.0,
        endGn = 3.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = 0.0,
        heartline = 1.1,
    })
    assertTrue(res.endState.worldRoll ~= nil, "world roll upright valid")
    assertNear(res.endState.worldRoll, 0.0, math.rad(0.2), "world roll converges to 0 deg")
    assertNear(res.endState.rollRate, 0.0, 1e-6, "world roll ends at 0 roll rate")
end

-- 7. Quartic World Roll: land inverted (180 deg) from 0 deg upright!
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 25.0,
        startGn = 1.0,
        endGn = 0.5,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = math.pi,
        heartline = 1.1,
    })
    assertTrue(res.endState.worldRoll ~= nil, "world roll inverted valid")
    local err = math.abs(Easing.wrapAngle(res.endState.worldRoll - math.pi))
    assertNear(err, 0.0, math.rad(0.2), "world roll converges to 180 deg")
end

-- 8. Cubic Continuous Roll Rate (deg/s)
do
    local startRate = math.rad(60.0)
    local endRate = math.rad(120.0)
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 25.0,
        startGn = 0.0,
        endGn = 0.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.0,
        rollMode = Solver.ROLL_CUBIC_RATE,
        rollValue = endRate,
        startRollRate = startRate,
        heartline = 1.1,
    })
    assertNear(res.samples[1].rollRate, startRate, 1e-6, "cubic rate start")
    assertNear(res.endState.rollRate, endRate, 1e-6, "cubic rate end")
end

-- 9. Adaptive / Uniform Resampler
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 5, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 30.0,
        startGn = 1.0,
        endGn = 4.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 2.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = math.rad(90.0),
        heartline = 1.1,
    })
    local pts = Sampler.Resample(res.samples, {
        targetLength = 4.0,
        maxAngleRad = math.rad(20.0),
        maxRollRad = math.rad(25.0),
    })
    assertTrue(#pts >= 10 and #pts <= 30, "uniform segment count reasonable (" .. #pts .. ")")
    assertNear(pts[1].t, 0.0, 1e-6, "sampler keeps first point")
    assertNear(pts[#pts].t, 2.0, 1e-6, "sampler keeps last point")
    -- Check no tiny stub at end
    local lastSegLen = pts[#pts].arcLength - pts[#pts - 1].arcLength
    assertTrue(lastSegLen >= 2.0, "no tiny tail stub (" .. string.format("%.2f", lastSegLen) .. "m)")
end

-- 10. Vertical Loop Inversion: pitching past +90 deg goes upside down cleanly without flipping!
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 5, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 32.0,
        startGn = 4.0,
        endGn = 4.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 2.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
    })
    -- Should have pitched past vertical (+90 deg) so F.z < 0 (going backwards at top of loop) and U.y < 0 (upside down!)
    assertTrue(res.endState.F.z < -0.5, "vertical loop pitches past vertical into backward heading")
    assertTrue(res.endState.U.y < -0.5, "vertical loop goes upside down (U.y < -0.5)")
    assertNear(res.endState.spinePos.x, 0.0, 1e-3, "vertical loop stays in plane")
end

-- 11. SpeedSim: Station -> Lift Hill -> Drop -> Launch -> Brake
do
    local SpeedSim = require("plancofvd.speedsim")
    local v = 0.0
    v = SpeedSim.StepSegment(v, { kind = "station", length = 16, startY = 5, endY = 5, stationExitSpeed = 4.0 }, 1.0)
    assertNear(v, 4.0, 1e-6, "speedsim station exit")
    v = SpeedSim.StepSegment(v, { kind = "lift", length = 80, startY = 5, endY = 45, liftSpeed = 3.6 }, 1.0)
    assertNear(v, 3.6, 1e-6, "speedsim lift crest")
    v = SpeedSim.StepSegment(v, { kind = "track", length = 60, startY = 45, endY = 5 }, 1.0)
    assertTrue(v > 25.0 and v < 29.0, "speedsim 40m drop speed (" .. string.format("%.1f", v) .. " m/s)")
    v = SpeedSim.StepSegment(v, { kind = "launch", length = 40, startY = 5, endY = 5, boosterAccel = 12.0, boosterMaxSpeed = 35.0 }, 1.0)
    assertNear(v, 35.0, 0.5, "speedsim launch target speed")
    -- Launch length + acceleration accuracy (frictionless kinematic check + real PC2 drag check):
    local vShort = SpeedSim.StepSegment(4.0, { kind = "launch", length = 12, startY = 5, endY = 5, boosterAccel = 5.0, boosterMaxSpeed = 35.0 }, 0.0)
    assertNear(vShort, math.sqrt(4.0 * 4.0 + 2.0 * 5.0 * 12.0), 0.3, "speedsim short launch accel-limited")
    -- High-accel 20m launch (25 m/s^2) starting at 4 m/s reaches sqrt(16 + 1000) = 31.87 m/s (below 45 m/s cap)
    local vHigh = SpeedSim.StepSegment(4.0, { kind = "launch", length = 20, startY = 5, endY = 5, boosterAccel = 25.0, boosterMaxSpeed = 45.0 }, 0.0)
    assertNear(vHigh, math.sqrt(4.0 * 4.0 + 2.0 * 25.0 * 20.0), 0.4, "speedsim high-accel launch")
    -- Real PC2 friction causes realistic speed loss across a flat 80m brake/coast run
    v = SpeedSim.StepSegment(v, { kind = "brake", length = 80, startY = 5, endY = 5, brakeDecel = 10.0, brakeMinSpeed = 8.0 }, 1.0)
    assertTrue(v >= 5.5 and v <= 8.2, "speedsim brake min speed + rolling friction (" .. string.format("%.2f", v) .. ")")
end

-- 12. Geometric G-force verification at high launch speed (45 m/s, -1.0 g airtime hill)
do
    local dt = 0.01
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 30, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 45.0,
        startGn = -1.0,
        endGn = -1.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
        dt = dt,
    })
    -- Measure actual felt vertical G from finite-difference heartline acceleration at midpoint
    local mid = math.floor(#res.samples / 2)
    local p0 = res.samples[mid - 1].heartPos
    local p1 = res.samples[mid].heartPos
    local p2 = res.samples[mid + 1].heartPos
    local aVec = {
        x = (p2.x - 2.0 * p1.x + p0.x) / (dt * dt),
        y = (p2.y - 2.0 * p1.y + p0.y) / (dt * dt),
        z = (p2.z - 2.0 * p1.z + p0.z) / (dt * dt),
    }
    -- Felt G along U = ((aVec - gVec) . U) / g, where gVec = (0, -9.81, 0)
    local U = res.samples[mid].U
    local feltGn = (aVec.x * U.x + (aVec.y + 9.81) * U.y + aVec.z * U.z) / 9.81
    assertNear(feltGn, -1.0, 0.08, "high-speed -1.0g geometric accuracy")
end

-- 13. World Roll secant solver converges tightly even on 45 deg banked 3G turn -> 0 deg upright
do
    local r45 = Vec3.rotateAxis(Vec3.new(1, 0, 0), Vec3.new(0, 0, 1), math.rad(45.0))
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 0, 1),
        startR = r45,
        startSpeed = 28.0,
        startGn = 3.0,
        endGn = 3.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = 0.0,
        heartline = 1.1,
    })
    assertTrue(res.endState.worldRoll ~= nil, "45->0 world roll valid")
    assertNear(res.endState.worldRoll, 0.0, math.rad(0.2), "45->0 3G secant world roll converges to 0 deg")
end

-- 14. Gizmos per-node baseline prevents inherited PC2 curve/pitch after banked turns from leaking into Lat G
do
    local Gizmos = require("plancofvd.gizmos")
    local baseline = { slope = math.rad(5.0), curve = math.rad(18.0), bank = math.rad(90.0) }
    local mapped = Gizmos.MapHandleData(
        { nSlope = math.rad(5.0), nCurve = math.rad(18.0), nBank = math.rad(90.0), nLength = 10.0 },
        baseline,
        Solver.ROLL_QUARTIC_WORLD,
        { gN = 3.0, gL = 0.0, rollRate = 0.0 }
    )
    assertNear(mapped.endGn, 3.0, 1e-6, "baseline preserves startGn")
    assertNear(mapped.endGl, 0.0, 1e-6, "baseline prevents inherited curve from creating 0.6g laterals")
    assertNear(mapped.rollValue, 0.0, 1e-6, "untouched world roll handle gives 0 offset (natural zero-roll)")
end

-- 15. World Roll respects intended roll direction (-180 rolls left, +180 rolls right)
do
    local resLeft = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 25.0,
        startGn = 0.0,
        endGn = 0.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = -math.pi,
        baseBank = 0.0,
        heartline = 1.1,
    })
    local resRight = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 25.0,
        startGn = 0.0,
        endGn = 0.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = math.pi,
        baseBank = 0.0,
        heartline = 1.1,
    })
    assertTrue(resLeft.endState.solvedRollDelta < -math.rad(170.0), "world roll -180 rolls left (negative delta)")
    assertTrue(resRight.endState.solvedRollDelta > math.rad(170.0), "world roll +180 rolls right (positive delta)")
end

-- 16. World Roll 0 deg going straight over a vertical loop stays perfectly straight (no barrel roll!)
do
    local r1 = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
        startSpeed = 27.8, startGn = 1.0, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0, baseBank = 0.0, heartline = 1.1,
    })
    local e1 = r1.endState
    local r2 = Solver.Integrate({
        startPos = e1.spinePos, startF = e1.F, startR = e1.R,
        startSpeed = e1.speed, startGn = 3.0, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 0.5, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0, baseBank = 0.0, heartline = 1.1,
    })
    local e2 = r2.endState
    local r3 = Solver.Integrate({
        startPos = e2.spinePos, startF = e2.F, startR = e2.R,
        startSpeed = e2.speed, startGn = 3.0, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0, baseBank = 0.0, heartline = 1.1,
    })
    assertNear(r3.endState.solvedRollDelta, 0.0, 1e-6, "vertical loop piece 3 stays straight (0 roll delta)")
    assertNear(r3.endState.spinePos.x, 0.0, 1e-3, "vertical loop piece 3 stays in vertical plane")
end

-- 17. Gizmos.UnmapToHandleData round-trips cleanly back through MapHandleData for all 3 roll modes
do
    local Gizmos = require("plancofvd.gizmos")
    local baseline = { slope = math.rad(25.0), curve = math.rad(12.0), bank = math.rad(45.0) }
    local startState = { gN = 2.0, gL = 0.2, rollRate = math.rad(30.0) }
    local cases = {
        { mode = Solver.ROLL_QUARTIC_DELTA, target = { endGn = 3.8, endGl = -0.4, rollValue = math.rad(90.0), duration = 1.6 } },
        { mode = Solver.ROLL_QUARTIC_WORLD, target = { endGn = 0.5, endGl = 0.0, rollValue = math.rad(-180.0), duration = 1.2 } },
        { mode = Solver.ROLL_CUBIC_RATE,    target = { endGn = 1.5, endGl = 0.3, rollValue = math.rad(120.0), duration = 0.8 } },
    }
    for _, c in ipairs(cases) do
        local h = Gizmos.UnmapToHandleData(c.target, baseline, c.mode, startState)
        local round = Gizmos.MapHandleData(h, baseline, c.mode, startState)
        assertNear(round.endGn, c.target.endGn, 1e-6, "unmap/map endGn " .. c.mode)
        assertNear(round.endGl, c.target.endGl, 1e-6, "unmap/map endGl " .. c.mode)
        assertNear(round.rollValue, c.target.rollValue, 1e-6, "unmap/map rollValue " .. c.mode)
        assertNear(round.duration, c.target.duration, 1e-6, "unmap/map duration " .. c.mode)
    end
end

-- 18. Live Heartline Telemetry accurately measures 4.0 g at apex of tight 4.0 g vertical loop
-- (even where PC2's spine bogie heatmap reads ~5.75 g!)
do
    local Telemetry = require("plancofvd.telemetry")
    local dt = 0.01
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0),
        startF = Vec3.new(0, 0, 1),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 26.9,
        startGn = 4.0,
        endGn = 4.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 2.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
        dt = dt,
    })
    local tel = Telemetry.new()
    local apexVertG = nil
    for i = 1, #res.samples do
        local s = res.samples[i]
        tel:StepSample(s.spinePos, s.F, s.R, s.U, s.speed, 1.1, dt)
        if s.U.y < -0.95 and apexVertG == nil then
            apexVertG = tel.vertG
        end
    end
    assertTrue(apexVertG ~= nil, "telemetry sampled loop apex")
    assertNear(apexVertG, 4.0, 0.12, "live heartline telemetry measures ~4.0g at loop apex")
    assertNear(tel.maxLatG, 0.0, 0.05, "live heartline telemetry measures ~0g lat on vertical loop")
end

-- 19. Train-Length CoM Energy Correction: a 12m train over a 4g vertical loop apex moves faster
-- than a point-mass (because front/back cars hang lower), so the solver widens the loop top
-- and maintains exact 4.0g heartline force!
do
    local dt = 0.01
    local rPoint = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
        startSpeed = 26.9, trainLength = 0.0,
        startGn = 4.0, endGn = 4.0, startGl = 0.0, endGl = 0.0,
        duration = 2.0, rollMode = Solver.ROLL_QUARTIC_DELTA, rollValue = 0.0, heartline = 1.1, dt = dt,
    })
    local rTrain = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
        startSpeed = 26.9, trainLength = 12.0,
        startGn = 4.0, endGn = 4.0, startGl = 0.0, endGl = 0.0,
        duration = 2.0, rollMode = Solver.ROLL_QUARTIC_DELTA, rollValue = 0.0, heartline = 1.1, dt = dt,
    })
    local apexSpeedPoint, apexSpeedTrain = 999, 999
    for i = 1, #rPoint.samples do
        if rPoint.samples[i].U.y < -0.95 and rPoint.samples[i].speed < apexSpeedPoint then
            apexSpeedPoint = rPoint.samples[i].speed
        end
    end
    for i = 1, #rTrain.samples do
        if rTrain.samples[i].U.y < -0.95 and rTrain.samples[i].speed < apexSpeedTrain then
            apexSpeedTrain = rTrain.samples[i].speed
        end
    end
    assertTrue(apexSpeedTrain > apexSpeedPoint + 0.3, "12m train CoM carries higher speed over loop apex")
    -- Verify actual geometric heartline G at the CoM-adjusted loop apex is still ~4.0g!
    local Telemetry = require("plancofvd.telemetry")
    local tel = Telemetry.new()
    local apexG = nil
    for i = 1, #rTrain.samples do
        local s = rTrain.samples[i]
        tel:StepSample(s.spinePos, s.F, s.R, s.U, s.speed, 1.1, dt)
        if s.U.y < -0.95 and apexG == nil then
            apexG = tel.vertG
        end
    end
    assertNear(apexG, 4.0, 0.15, "12m train CoM-corrected loop hits ~4.0g at heartline apex")
end

-- 20. Multi-car Lift-Crest Rear-Train Model: 12.2m train cresting off a 45 deg lift at 2.2 m/s
-- does not stall or overestimate drop speed, letting an 8-car middle car hit full ~-1.0g!
do
    local liftF = Vec3.normalize(Vec3.new(0, math.sin(math.rad(45)), math.cos(math.rad(45))))
    local liftU = Vec3.normalize(Vec3.cross(liftF, Vec3.new(1, 0, 0)))
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 30, 0), startF = liftF, startR = Vec3.new(1, 0, 0),
        startSpeed = 2.2, trainLength = 12.2,
        liftTail = { distSinceLift = 0.0, liftFy = liftF.y, liftSpeed = 2.2 },
        startGn = liftU.y, endGn = -1.0, startGl = 0.0, endGl = 0.0,
        duration = 2.0, rollMode = Solver.ROLL_QUARTIC_DELTA, rollValue = 0.0, heartline = 1.1,
        friction = { dynamicFriction = 0.035, airResistance = 0.0004, frictionMultiplier = 1.0 },
        dt = 0.01,
    })
    assertTrue(not res.stalled, "lift-crest drop never stalls below lift speed")
    -- At end of 2.0s crest transition, speed should be realistic (~5-7 m/s, not blown up to 10+ m/s)
    assertTrue(res.endState.speed >= 4.0 and res.endState.speed <= 7.5,
        "lift-crest rear-train speed realistic (" .. string.format("%.2f", res.endState.speed) .. " m/s)")
end

-- 21. SpeedSim.SimulateChain multi-car distributed train physics:
-- Downward chain lift + flat turnaround with 12.2m train naturally accounts for rear cars still on lift
-- (avoiding the point-mass speed overshoot), while LSM launches still hit target speed accurately.
do
    local SpeedSim = require("plancofvd.speedsim")
    local fric = { dynamicFriction = 0.035, airResistance = 0.0004, frictionMultiplier = 1.0 }
    local buzzardSegs = {
        { kind = "lift",  length = 67.0, startY = 0.0,  endY = 43.0, liftSpeed = 2.22 },
        { kind = "lift",  length = 6.1,  startY = 43.0, endY = 45.1, liftSpeed = 2.22 },
        { kind = "lift",  length = 6.1,  startY = 45.1, endY = 42.8, liftSpeed = 2.22 },
        { kind = "track", length = 6.1,  startY = 42.8, endY = 41.25 },
        { kind = "track", length = 24.4, startY = 41.25, endY = 41.25 },
    }
    local vPm = SpeedSim.SimulateChain(buzzardSegs, fric, 0.0)
    local vMulti = SpeedSim.SimulateChain(buzzardSegs, fric, 12.2)
    assertTrue(vMulti < vPm - 0.5,
        string.format("multi-car lift crest reduces overshoot (pm=%.2f multi=%.2f)", vPm, vMulti))
    assertTrue(vMulti >= 5.5 and vMulti <= 7.0,
        string.format("multi-car Buzzard turnaround speed realistic (%.2f m/s)", vMulti))

    -- Multi-car LSM launch (22.9m, 27.8 m/s target, 35 m/s^2 accel, 15.6m train) still hits ~27.8 m/s
    local launchSegs = {
        { kind = "station", length = 16.0, startY = 5.0, endY = 5.0, stationExitSpeed = 4.0 },
        { kind = "launch",  length = 22.9, startY = 5.0, endY = 5.0, boosterAccel = 35.0, boosterMaxSpeed = 27.8 },
    }
    local vLaunch = SpeedSim.SimulateChain(launchSegs, fric, 15.6)
    assertNear(vLaunch, 27.8, 0.5, "multi-car 35 m/s^2 LSM launch hits 27.8 m/s target")
end

-- 22. Continuous Roll -> Quartic World Roll seamless catch:
-- Starting from +120 deg/s ongoing continuous roll at 180 deg inverted, switching to Quartic World Roll
-- targeting 360 deg (0 deg upright) smoothly preserves 120 deg/s at entry, decelerates to 0 deg/s at exit,
-- and lands dead-on 0 deg world upright!
do
    local r180 = Vec3.rotateAxis(Vec3.new(1, 0, 0), Vec3.new(0, 0, 1), math.pi)
    local startRate = math.rad(120.0)
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0), startF = Vec3.new(0, 0, 1), startR = r180,
        startSpeed = 25.0, startGn = 0.0, endGn = 1.0, startGl = 0.0, endGl = 0.0,
        duration = 1.5,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = 2.0 * math.pi,
        baseBank = math.pi,
        startRollRate = startRate,
        heartline = 1.1,
    })
    assertNear(res.samples[1].rollRate, startRate, 1e-6, "world roll preserves ongoing +120 deg/s continuous roll rate at entry")
    assertNear(res.endState.rollRate, 0.0, 1e-6, "world roll smoothly finishes at 0 deg/s roll rate")
    assertTrue(res.endState.worldRoll ~= nil, "world roll after continuous roll valid")
    assertNear(Easing.wrapAngle(res.endState.worldRoll), 0.0, math.rad(0.25), "world roll lands dead-on 0 deg upright")
end

-- 23. High-G Continuous Roll (+180 deg/s, 3.5g) -> World Roll 0 deg -> -1.0g Airtime Hill
-- Verifies World Roll lands dead-on 0 deg upright so the following airtime hill has ZERO sideways drift!
do
    local rBank = Vec3.rotateAxis(Vec3.new(1, 0, 0), Vec3.new(0, 0, 1), math.rad(70.0))
    local catchRes = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = rBank,
        startSpeed = 28.0, startGn = 3.5, endGn = 1.0, startGl = 0.0, endGl = 0.0,
        duration = 1.2,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = 0.0,
        baseBank = math.rad(70.0),
        startRollRate = math.rad(180.0),
        heartline = 1.1,
    })
    local ce = catchRes.endState
    assertTrue(ce.worldRoll ~= nil, "high-G catch world roll valid")
    assertNear(Easing.wrapAngle(ce.worldRoll), 0.0, math.rad(0.2), "high-G continuous->world lands dead-on 0 deg")

    -- Follow with a -1.0g airtime hill at 0 roll and 0 lat G: horizontal heading must stay straight!
    local hillRes = Solver.Integrate({
        startPos = ce.spinePos, startF = ce.F, startR = ce.R,
        startSpeed = ce.speed, startGn = 1.0, endGn = -1.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0,
        rollMode = Solver.ROLL_QUARTIC_DELTA,
        rollValue = 0.0,
        heartline = 1.1,
    })
    local hStart = math.atan(ce.F.x, ce.F.z)
    local hEnd = math.atan(hillRes.endState.F.x, hillRes.endState.F.z)
    assertNear(Easing.wrapAngle(hEnd - hStart), 0.0, math.rad(0.3), "airtime hill after world-roll 0 has zero lateral drift")
end

-- 24. Dead-vertical Quartic World Roll seamlessly falls back to local delta roll (vertical top-hat twist!)
do
    local res = Solver.Integrate({
        startPos = Vec3.new(0, 20, 0),
        startF = Vec3.new(0, 1, 0),
        startR = Vec3.new(1, 0, 0),
        startSpeed = 28.0,
        startGn = 0.0,
        endGn = 0.0,
        startGl = 0.0,
        endGl = 0.0,
        duration = 1.0,
        rollMode = Solver.ROLL_QUARTIC_WORLD,
        rollValue = math.rad(90.0),
        baseBank = 0.0,
        heartline = 1.1,
    })
    assertNear(res.endState.solvedRollDelta, math.rad(90.0), 1e-5, "dead-vertical quartic rolls cleanly +90 deg")
    assertNear(res.endState.F.y, 1.0, 1e-4, "dead-vertical climb stays straight up while twisting")
end

-- 25. Multi-car Trim Brakes & Block Brakes in SpeedSim.SimulateChain
do
    local SpeedSim = require("plancofvd.speedsim")
    local fric = { dynamicFriction = 0.030, airResistance = 0.0003, frictionMultiplier = 1.0 }

    -- Short 8m trim brake (12 m/s^2 decel, 10 m/s min) after a 28 m/s launch on a 12m train:
    -- Full deceleration over 8m should slow from ~28 m/s down to sqrt(28^2 - 2*12*8) ~ 24.3 m/s (NOT diluted by 5x!)
    local trimSegs = {
        { kind = "station", length = 16.0, startY = 5.0, endY = 5.0, stationExitSpeed = 4.0 },
        { kind = "launch",  length = 24.0, startY = 5.0, endY = 5.0, boosterAccel = 30.0, boosterMaxSpeed = 28.0 },
        { kind = "brake",   length = 8.0,  startY = 5.0, endY = 5.0, brakeDecel = 12.0, brakeMinSpeed = 10.0, isBlockBrake = false },
    }
    local vTrim = SpeedSim.SimulateChain(trimSegs, fric, 12.0)
    assertTrue(vTrim >= 23.0 and vTrim <= 25.2,
        string.format("trim brake slows 28 m/s train accurately over 8m (got %.2f m/s)", vTrim))

    -- Long block brake (40m, 10 m/s^2 decel, 5 m/s target) trims 28 m/s train all the way down to 5.0 m/s
    local blockFastSegs = {
        { kind = "station", length = 16.0, startY = 5.0, endY = 5.0, stationExitSpeed = 4.0 },
        { kind = "launch",  length = 24.0, startY = 5.0, endY = 5.0, boosterAccel = 30.0, boosterMaxSpeed = 28.0 },
        { kind = "brake",   length = 40.0, startY = 5.0, endY = 5.0, brakeDecel = 10.0, brakeMinSpeed = 5.0, isBlockBrake = true },
    }
    local vBlockFast = SpeedSim.SimulateChain(blockFastSegs, fric, 12.0)
    assertNear(vBlockFast, 5.0, 0.3, "block brake trims fast train cleanly down to 5.0 m/s")

    -- Block brake drive tyres also maintain 5.0 m/s when a slow train enters
    local blockSlowSegs = {
        { kind = "station", length = 16.0, startY = 5.0, endY = 5.0, stationExitSpeed = 2.5 },
        { kind = "brake",   length = 12.0, startY = 5.0, endY = 5.0, brakeDecel = 10.0, brakeMinSpeed = 5.0, isBlockBrake = true },
    }
    local vBlockSlow = SpeedSim.SimulateChain(blockSlowSegs, fric, 12.0)
    assertNear(vBlockSlow, 5.0, 0.3, "block brake drive tyres hold slow train at 5.0 m/s")
end

-- 26. Outamax Raid over-vertical sequence: smooth monotonic Quartic roll across 0 -> +/-1 -> +/-90 -> +/-180
-- (no 90-degree snap at +/-1 deg and no direction reversal!)
do
    local r2 = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
        startSpeed = 27.8, startGn = 1.0, endGn = 4.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0, baseBank = 0.0, heartline = 1.1,
    })
    local e2 = r2.endState
    local r3 = Solver.Integrate({
        startPos = e2.spinePos, startF = e2.F, startR = e2.R,
        startSpeed = e2.speed, startGn = 4.0, endGn = 4.0, startGl = 0.0, endGl = 0.0,
        duration = 0.3, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0, baseBank = 0.0, heartline = 1.1,
    })
    local e3 = r3.endState

    local function evalP4(deg)
        local r4 = Solver.Integrate({
            startPos = e3.spinePos, startF = e3.F, startR = e3.R,
            startSpeed = e3.speed, startGn = 4.0, endGn = 0.0, startGl = 0.0, endGl = 0.0,
            duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = math.rad(deg), baseBank = 0.0, heartline = 1.1,
        })
        return math.deg(r4.endState.solvedRollDelta or 0.0),
               math.deg(r4.endState.targetWorldRoll or 0.0),
               math.deg(r4.endState.worldRoll or 0.0)
    end

    local d0, _, act0         = evalP4(0)
    local dP1, _, _           = evalP4(1)
    local dM1, _, _           = evalP4(-1)
    local dP90, _, act90      = evalP4(90)
    local dP180, _, act180    = evalP4(180)
    assertNear(d0, 0.0, 0.1, "over-vertical roll=0 stays 0 deg")
    assertNear(math.abs(act0), 180.0, 0.5, "over-vertical inverted actual worldRoll is 180 deg")
    assertTrue(dP1 > 0.0 and dP1 < 5.0, "over-vertical roll=+1 deg has zero snap (got " .. string.format("%.2f", dP1) .. ")")
    assertTrue(dM1 < 0.0 and dM1 > -5.0, "over-vertical roll=-1 deg has zero snap (got " .. string.format("%.2f", dM1) .. ")")
    assertTrue(dP90 > dP1 + 30.0 and dP180 > dP90 + 30.0,
        string.format("over-vertical roll is monotonic (+1=%.1f, +90=%.1f, +180=%.1f)", dP1, dP90, dP180))
    assertTrue(act90 < -100.0 and act180 > act90 + 20.0,
        string.format("over-vertical actual worldRoll advances smoothly (+90=%.1f, +180=%.1f)", act90, act180))
end

-- 27. Premium Rides Launched LSM (100 kph -> 4g, 1g lat -> Piece 2: 4g):
-- Regression test for zero snap when sweeping Lateral G past 2.7g AND zero snap when rolling at 0g lat!
do
    local fric = { dynamicFriction = 0.03, airResistance = 0.0005, frictionMultiplier = 1.0 }
    -- Symptom A & B in BOTH absolute and natural-relative World Roll modes (in-game handle mode)!
    for _, relMode in ipairs({ false, true }) do
        local label = relMode and "natural-world" or "abs-world"
        local p1 = Solver.Integrate({
            startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
            startSpeed = 27.78, startGn = 1.0, endGn = 4.0, startGl = 0.0, endGl = 1.0,
            duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0,
            rollRelativeToNatural = relMode, baseBank = 0.0,
            heartline = 1.1, friction = fric, trainLength = 12.0,
        }).endState

        -- Symptom A: sweep Lateral G 0.0g .. 3.0g in 0.1g steps (must never snap at 2.7g -> 2.8g!)
        local prevPosA = nil
        local maxJumpA = 0.0
        for i = 0, 30 do
            local e2 = Solver.Integrate({
                startPos = p1.spinePos, startF = p1.F, startR = p1.R,
                startSpeed = p1.speed, startPointMassSpeed = p1.pointMassSpeed,
                startGn = p1.gN, endGn = 4.0, startGl = p1.gL, endGl = i * 0.1,
                duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0,
                rollRelativeToNatural = relMode, baseBank = 0.0,
                heartline = 1.1, friction = fric, trainLength = 12.0,
            }).endState
            if prevPosA ~= nil then
                local d = Vec3.len(Vec3.sub(e2.spinePos, prevPosA))
                if d > maxJumpA then maxJumpA = d end
            end
            prevPosA = e2.spinePos
        end
        assertTrue(maxJumpA < 0.35, label .. " sweeping Lateral G 0..3g has zero snap (max jump=" .. string.format("%.3fm", maxJumpA) .. ")")

        -- Symptom B: at Lateral G = 0.0g, sweep Roll -180..+180 deg in 5 deg steps (must never snap left or right!)
        local prevPosB = nil
        local maxJumpB = 0.0
        for deg = -180, 180, 5 do
            local e2 = Solver.Integrate({
                startPos = p1.spinePos, startF = p1.F, startR = p1.R,
                startSpeed = p1.speed, startPointMassSpeed = p1.pointMassSpeed,
                startGn = p1.gN, endGn = 4.0, startGl = p1.gL, endGl = 0.0,
                duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = math.rad(deg),
                rollRelativeToNatural = relMode, baseBank = 0.0,
                heartline = 1.1, friction = fric, trainLength = 12.0,
            }).endState
            if prevPosB ~= nil then
                local d = Vec3.len(Vec3.sub(e2.spinePos, prevPosB))
                if d > maxJumpB then maxJumpB = d end
            end
            prevPosB = e2.spinePos
        end
        assertTrue(maxJumpB < 0.8, label .. " sweeping Roll -180..+180 deg at 0g lat has zero snap (max jump=" .. string.format("%.3fm", maxJumpB) .. ")")
    end
end

-- 28. Natural zero-roll default in Quartic (World) mode:
-- 100 kph launch -> 3.0g +40 deg bank -> Piece 3 untouched matches Cubic 0 deg/s exactly,
-- while dragging the Roll handle dials exact 40.0 deg / 90.0 deg World Roll with zero snap!
do
    local fric = { dynamicFriction = 0.03, airResistance = 0.0005, frictionMultiplier = 1.0 }
    local p2 = Solver.Integrate({
        startPos = Vec3.new(0, 10, 0), startF = Vec3.new(0, 0, 1), startR = Vec3.new(1, 0, 0),
        startSpeed = 27.78, startGn = 1.0, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = math.rad(40.0),
        rollRelativeToNatural = true, baseBank = 0.0, heartline = 1.1, friction = fric, trainLength = 12.0,
    }).endState
    assertNear(math.deg(p2.worldRoll), 40.0, 0.05, "piece 2 hits exact 40.0 deg world roll")

    local p3Cubic = Solver.Integrate({
        startPos = p2.spinePos, startF = p2.F, startR = p2.R,
        startSpeed = p2.speed, startPointMassSpeed = p2.pointMassSpeed,
        startGn = p2.gN, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_CUBIC_RATE, rollValue = 0.0,
        heartline = 1.1, friction = fric, trainLength = 12.0,
    }).endState
    local p3WorldDefault = Solver.Integrate({
        startPos = p2.spinePos, startF = p2.F, startR = p2.R,
        startSpeed = p2.speed, startPointMassSpeed = p2.pointMassSpeed,
        startGn = p2.gN, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = 0.0,
        rollRelativeToNatural = true, baseBank = math.rad(40.0), heartline = 1.1, friction = fric, trainLength = 12.0,
    }).endState
    assertTrue(Vec3.len(Vec3.sub(p3WorldDefault.spinePos, p3Cubic.spinePos)) < 0.08,
        "piece 3 default World Roll closely matches Cubic 0 deg/s (zero unwanted counter-roll)")
    assertNear(math.deg(p3WorldDefault.worldRoll), math.floor(math.deg(p3Cubic.worldRoll) + 0.5), 0.02,
        "piece 3 default World Roll snaps cleanly to nearest whole degree (76.0 deg)")
    assertTrue(math.abs(math.deg(p3WorldDefault.solvedRollDelta)) < 0.6,
        "piece 3 default World Roll stays within <0.6 deg of pure zero-roll")

    -- Dragging Roll handle left by -36 deg dials exact 40.0 deg World Roll!
    local p3World40 = Solver.Integrate({
        startPos = p2.spinePos, startF = p2.F, startR = p2.R,
        startSpeed = p2.speed, startPointMassSpeed = p2.pointMassSpeed,
        startGn = p2.gN, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = math.rad(-36.0),
        rollRelativeToNatural = true, baseBank = math.rad(40.0), heartline = 1.1, friction = fric, trainLength = 12.0,
    }).endState
    assertNear(math.deg(p3World40.worldRoll), 40.0, 0.05, "dragging Roll handle dials exact 40.0 deg world roll")

    -- Dragging Roll handle right by +14 deg dials exact 90.0 deg World Roll!
    local p3World90 = Solver.Integrate({
        startPos = p2.spinePos, startF = p2.F, startR = p2.R,
        startSpeed = p2.speed, startPointMassSpeed = p2.pointMassSpeed,
        startGn = p2.gN, endGn = 3.0, startGl = 0.0, endGl = 0.0,
        duration = 1.0, rollMode = Solver.ROLL_QUARTIC_WORLD, rollValue = math.rad(14.0),
        rollRelativeToNatural = true, baseBank = math.rad(40.0), heartline = 1.1, friction = fric, trainLength = 12.0,
    }).endState
    assertNear(math.deg(p3World90.worldRoll), 90.0, 0.05, "dragging Roll handle dials exact 90.0 deg world roll")
end

print(string.format("Tests complete: %d passed, %d failed", passed, failed))
if failed > 0 then
    os.exit(1)
end
