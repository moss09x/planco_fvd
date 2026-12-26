local global = _G
---@diagnostic disable-next-line: undefined-field
local api = global.api
local math = global.math
local string = global.string
local pcall = global.pcall
local type = global.type

local SpeedSim = {}

SpeedSim.GRAVITY = 9.81
SpeedSim.DEFAULT_STATION_SPEED = 4.0
SpeedSim.DEFAULT_LIFT_SPEED = 3.5
SpeedSim.DEFAULT_LAUNCH_ACCEL = 12.0
SpeedSim.DEFAULT_LAUNCH_SPEED = 28.0
SpeedSim.DEFAULT_BRAKE_DECEL = 8.0
SpeedSim.DEFAULT_DYN_FRICTION = 0.038
SpeedSim.DEFAULT_AIR_DRAG = 0.00045

local function distSq(a, b)
    local dx = a.x - b.x
    local dy = a.y - b.y
    local dz = a.z - b.z
    return dx * dx + dy * dy + dz * dz
end

local function dragAccel(v, frictionOrMult, gMult)
    local g = SpeedSim.GRAVITY
    local dynFric = SpeedSim.DEFAULT_DYN_FRICTION
    local airRes = SpeedSim.DEFAULT_AIR_DRAG
    local fMult = 1.0
    if type(frictionOrMult) == "table" then
        dynFric = frictionOrMult.dynamicFriction or dynFric
        airRes = frictionOrMult.airResistance or airRes
        fMult = frictionOrMult.frictionMultiplier or 1.0
    elseif type(frictionOrMult) == "number" then
        fMult = frictionOrMult
    end
    local gm = math.min(gMult or 1.0, 1.0)
    return (dynFric * gm * g + 0.5 * 1.225 * airRes * v * v) * fMult
end

--- Time-domain sub-stepped physics across one track segment descriptor.
--- Accurately integrates launches (length + acceleration + target speed + slope),
--- hydraulic launches (with release proportion), lift hills, brakes, drive tyres,
--- stations, gravity, and friction/air resistance.
function SpeedSim.StepSegment(v, seg, frictionMult)
    local g = SpeedSim.GRAVITY
    local L = math.max(0.01, seg.length or 4.0)
    local dy = (seg.endY or 0.0) - (seg.startY or 0.0)
    local sinTheta = math.max(-1.0, math.min(1.0, dy / L))
    local fMult = frictionMult or 1.0
    local vCur = math.max(0.5, v or SpeedSim.DEFAULT_STATION_SPEED)

    -- 1. Station
    if seg.kind == "station" then
        return math.max(1.5, seg.stationExitSpeed or SpeedSim.DEFAULT_STATION_SPEED)
    end

    -- 2. Chain / cable lift hill
    if seg.kind == "lift" then
        local liftV = math.max(1.5, seg.liftSpeed or SpeedSim.DEFAULT_LIFT_SPEED)
        local dt = 0.02
        local s = 0.0
        local vSim = vCur
        local iter = 0
        while s < L and iter < 5000 do
            local a = -g * sinTheta - dragAccel(vSim, fMult)
            vSim = vSim + a * dt
            if vSim < liftV then
                vSim = liftV
            end
            s = s + vSim * dt
            iter = iter + 1
        end
        return math.max(liftV, vSim)
    end

    -- 3. Launch / Booster / Hydraulic Launch (time-domain integration over length L)
    if seg.kind == "launch" then
        local targetV = math.max(2.0, seg.boosterMaxSpeed or SpeedSim.DEFAULT_LAUNCH_SPEED)
        local accel = math.max(0.5, seg.boosterAccel or SpeedSim.DEFAULT_LAUNCH_ACCEL)
        local poweredLen = L * math.max(0.1, math.min(1.0, seg.releaseProportion or 1.0))

        local dt = 0.005
        local s = 0.0
        local vSim = vCur
        local iter = 0
        while s < L and iter < 20000 do
            local a
            if s <= poweredLen and vSim < targetV then
                -- Powered launch drive: PC2's BoosterAcceleration is net drive acceleration (only opposed by slope gravity)
                a = accel - g * sinTheta
                if a < 0.1 then
                    a = math.max(0.1, accel)
                end
                local vNext = vSim + a * dt
                if vNext >= targetV then
                    vNext = targetV
                end
                local ds = 0.5 * (vSim + vNext) * dt
                s = s + ds
                vSim = vNext
            elseif s <= poweredLen and vSim >= targetV and seg.holdTargetSpeed then
                -- LSM/booster holding target speed once reached
                s = s + vSim * dt
            else
                -- Coasting after catch-car release or when already faster than booster target
                a = -g * sinTheta - dragAccel(vSim, fMult)
                local vNext = math.max(1.0, vSim + a * dt)
                s = s + 0.5 * (vSim + vNext) * dt
                vSim = vNext
            end
            iter = iter + 1
        end
        return math.max(1.5, vSim)
    end

    -- 4. Brakes / Block Brakes / Trim Brakes
    if seg.kind == "brake" then
        local minV = math.max(1.5, seg.brakeMinSpeed or 4.0)
        local decel = math.max(0.5, seg.brakeDecel or (seg.isBlockBrake and 10.0 or SpeedSim.DEFAULT_BRAKE_DECEL))
        local dt = 0.01
        local s = 0.0
        local vSim = vCur
        local iter = 0
        while s < L and iter < 10000 do
            if vSim > minV then
                local a = -decel - g * sinTheta - dragAccel(vSim, fMult)
                local vNext = math.max(minV, vSim + a * dt)
                s = s + 0.5 * (vSim + vNext) * dt
                vSim = vNext
            elseif seg.isBlockBrake then
                -- Block sections have drive tyres that maintain at least minV
                vSim = minV
                s = s + vSim * dt
            else
                local a = -g * sinTheta - dragAccel(vSim, fMult)
                local vNext = math.max(1.0, vSim + a * dt)
                s = s + 0.5 * (vSim + vNext) * dt
                vSim = vNext
            end
            iter = iter + 1
        end
        return seg.isBlockBrake and math.max(minV, vSim) or math.max(1.0, vSim)
    end

    -- 5. Drive Tyres (ECS)
    if seg.kind == "drive" then
        local targetV = math.max(1.5, seg.ecsSpeed or 4.0)
        local dt = 0.02
        local s = 0.0
        local vSim = vCur
        local iter = 0
        while s < L and iter < 5000 do
            local a = -g * sinTheta - dragAccel(vSim, fMult)
            vSim = vSim + a * dt
            if vSim < targetV then
                vSim = targetV
            end
            s = s + vSim * dt
            iter = iter + 1
        end
        return math.max(targetV, vSim)
    end

    -- 6. Standard coasting track: sub-stepped energy integration (gravity + real per-train friction & air drag)
    local steps = math.max(1, math.ceil(L / 0.5))
    local ds = L / steps
    local dYStep = dy / steps
    local vSim = vCur
    -- Estimate normal G multiplier from segment slope/curvature (matches PC2's min(|G|, 1.0) rolling friction)
    local cosTheta = math.sqrt(math.max(0.0, 1.0 - sinTheta * sinTheta))
    local bendFactor = seg.bendAngle or 0.0
    for _ = 1, steps do
        local gCentrip = (vSim * vSim * (bendFactor / L)) / g
        local gMag = math.sqrt(cosTheta * cosTheta + gCentrip * gCentrip)
        local drag = dragAccel(vSim, fMult, gMag)
        local vSq = vSim * vSim - 2.0 * g * dYStep - 2.0 * drag * ds
        if vSq < 1.0 then
            vSim = 1.0
        else
            vSim = math.sqrt(vSq)
        end
    end
    return vSim
end

--- Reads a numeric TrackParam from api.track.GetTrackParams(section) safely.
local function getParam(tParams, keyName, fallbackId)
    if tParams == nil then
        return nil
    end
    local enumVal = (api ~= nil and api.track ~= nil and api.track[keyName]) or fallbackId
    if enumVal == nil then
        return nil
    end
    local v = tParams[enumVal]
    if type(v) == "number" then
        return v
    end
    if type(v) == "table" and type(v.value) == "number" then
        return v.value
    end
    return nil
end

--- Safely extracts the two distinct endpoints (pA, pB) and their outward/forward tangents
--- of a single section. Never passes 0 or out-of-range rail indices.
function SpeedSim.GetSectionEndpoints(sec)
    local okSel, singleSel = pcall(api.track.CreateSelectionOfSingleSection, sec)
    if not okSel or singleSel == nil then
        return nil, nil, nil
    end

    local okEnd, jp1 = pcall(function() return singleSel:GetJoinPoint(1, false) end)
    if not okEnd or jp1 == nil then
        return nil, nil, singleSel
    end

    local p1v = jp1:GetPos()
    if p1v == nil then
        return nil, nil, singleSel
    end
    local pA = { x = p1v:GetX(), y = p1v:GetY(), z = p1v:GetZ() }
    local fA = nil
    local okF1, f1v = pcall(function() return jp1:GetF() end)
    if okF1 and f1v ~= nil then
        fA = { x = f1v:GetX(), y = f1v:GetY(), z = f1v:GetZ() }
    end

    local pB, fB = nil, nil
    -- Primary: ReverseSelection gives the opposite join point via GetJoinPoint(1, false)
    local okRev, revSel = pcall(api.track.ReverseSelection, singleSel)
    if okRev and revSel ~= nil then
        local okSt, jp2 = pcall(function() return revSel:GetJoinPoint(1, false) end)
        if okSt and jp2 ~= nil then
            local p2v = jp2:GetPos()
            if p2v ~= nil then
                local cand = { x = p2v:GetX(), y = p2v:GetY(), z = p2v:GetZ() }
                if distSq(cand, pA) > 0.01 then
                    pB = cand
                    local okF2, f2v = pcall(function() return jp2:GetF() end)
                    if okF2 and f2v ~= nil then
                        fB = { x = f2v:GetX(), y = f2v:GetY(), z = f2v:GetZ() }
                    end
                end
            end
        end
    end

    -- Fallback: GetJoinPoint(1, true)
    if pB == nil then
        local okSt, jp2 = pcall(function() return singleSel:GetJoinPoint(1, true) end)
        if okSt and jp2 ~= nil then
            local p2v = jp2:GetPos()
            if p2v ~= nil then
                local cand = { x = p2v:GetX(), y = p2v:GetY(), z = p2v:GetZ() }
                if distSq(cand, pA) > 0.01 then
                    pB = cand
                    local okF2, f2v = pcall(function() return jp2:GetF() end)
                    if okF2 and f2v ~= nil then
                        fB = { x = f2v:GetX(), y = f2v:GetY(), z = f2v:GetZ() }
                    end
                end
            end
        end
    end

    if pB == nil then
        return nil, nil, singleSel
    end

    return pA, pB, singleSel, fA, fB
end

--- Classifies a PC2 track section into a SpeedSim segment descriptor.
local function describePC2Section(trackHolder, sec)
    local rawName = nil
    local elemName = ""
    local okName, n = pcall(api.track.GetElementName, sec)
    if okName and n then
        rawName = n
        elemName = string.lower(global.tostring(n))
    end

    local tParams = nil
    local okP, p = pcall(api.track.GetTrackParams, sec)
    if okP then
        tParams = p
    end

    local startPos, endPos, _, fA, fB = SpeedSim.GetSectionEndpoints(sec)
    if startPos == nil or endPos == nil then
        return nil
    end

    local length = math.sqrt(distSq(startPos, endPos))
    local okLen, l = pcall(api.track.CalcSectionLength, trackHolder, sec)
    if okLen and type(l) == "number" and l > 0.01 then
        length = l
    end

    -- Read all known PC2 TrackParam IDs (with enum fallbacks from PC2 1.5+)
    local liftSpeed = getParam(tParams, "TrackParam_ChainLiftSpeed", 0)
    local boosterMax = getParam(tParams, "TrackParam_BoosterMaxSpeed", 1)
        or getParam(tParams, "TrackParam_AltBoosterMaxSpeed", 43)
        or getParam(tParams, "TrackParam_HydraulicLaunchLauchSpeed", 16)
        or getParam(tParams, "TrackParam_HoldingSectionReleaseSpeed", 14)
    local boosterAccel = getParam(tParams, "TrackParam_BoosterAcceleration", 2)
        or getParam(tParams, "TrackParam_AltBoosterAcceleration", 44)
        or getParam(tParams, "TrackParam_HydraulicLaunchAcceleration", 19)
        or getParam(tParams, "TrackParam_HoldingSectionReleaseAcceleration", 15)
    local releaseProp = getParam(tParams, "TrackParam_HydraulicLaunchReleaseProportion", 23)
    local blockMaxSpeed = getParam(tParams, "TrackParam_BlockSectionMaxSpeed", 10)
    local brakeMin = getParam(tParams, "TrackParam_BrakeMinSpeed", 3) or blockMaxSpeed
    local brakeDecel = getParam(tParams, "TrackParam_BrakeDeceleration", 4)
    local isBlockBrake = (blockMaxSpeed ~= nil) or (string.find(elemName, "block", 1, true) ~= nil)
    local ecsSpeed = getParam(tParams, "TrackParam_ECSSpeed", 128)
    local stationExit = getParam(tParams, "TrackParam_StationExitSpeed", 6)
        or getParam(tParams, "TrackParam_NonStopStationSpeed", 42)

    local isStation = false
    if rawName ~= nil then
        local okSt, st = pcall(api.track.IsStationElement, trackHolder, rawName)
        if okSt and st then
            isStation = true
        end
    end

    local kind = "track"
    local holdTargetSpeed = true
    if isStation or stationExit ~= nil or string.find(elemName, "station", 1, true) then
        kind = "station"
    elseif boosterMax ~= nil or boosterAccel ~= nil
        or string.find(elemName, "launch", 1, true)
        or string.find(elemName, "boost", 1, true)
        or string.find(elemName, "lsm", 1, true)
        or string.find(elemName, "lim", 1, true)
        or string.find(elemName, "hydraulic", 1, true)
        or string.find(elemName, "catapult", 1, true)
    then
        kind = "launch"
        if releaseProp ~= nil or string.find(elemName, "hydraulic", 1, true) then
            holdTargetSpeed = false
        end
    elseif liftSpeed ~= nil or string.find(elemName, "lift", 1, true) or string.find(elemName, "chain", 1, true) then
        kind = "lift"
    elseif brakeMin ~= nil or brakeDecel ~= nil or isBlockBrake
        or string.find(elemName, "brake", 1, true)
        or string.find(elemName, "trim", 1, true)
        or string.find(elemName, "magnetic", 1, true)
        or string.find(elemName, "eddy", 1, true)
    then
        kind = "brake"
    elseif ecsSpeed ~= nil
        or string.find(elemName, "drive", 1, true)
        or string.find(elemName, "tyre", 1, true)
        or string.find(elemName, "tire", 1, true)
    then
        kind = "drive"
    end

    return {
        startPos = startPos,
        endPos = endPos,
        fA = fA,
        fB = fB,
        startY = startPos.y,
        endY = endPos.y,
        length = length,
        kind = kind,
        liftSpeed = liftSpeed,
        boosterMaxSpeed = boosterMax,
        boosterAccel = boosterAccel,
        releaseProportion = releaseProp,
        holdTargetSpeed = holdTargetSpeed,
        brakeMinSpeed = brakeMin,
        brakeDecel = brakeDecel,
        isBlockBrake = isBlockBrake,
        ecsSpeed = ecsSpeed,
        stationExitSpeed = stationExit,
    }
end

--- Multi-car distributed speed simulation along an ordered array of forward segments (1..N).
--- Models a train of length trainLength (effective bogie span 0.85*L) with 5 distributed mass points,
--- so lift crests, downward lifts, launches, brakes, and hills accurately capture multi-car CoM physics.
function SpeedSim.SimulateChain(forwardSegs, frictionParam, trainLength)
    local nSegs = #forwardSegs
    if nSegs == 0 then
        return SpeedSim.DEFAULT_STATION_SPEED
    end

    -- Fall back to single-segment stepping if trainLength is unknown/short
    if trainLength == nil or trainLength < 1.0 then
        local v = SpeedSim.DEFAULT_STATION_SPEED
        for i = 1, nSegs do
            v = SpeedSim.StepSegment(v, forwardSegs[i], frictionParam)
        end
        return v
    end

    local g = SpeedSim.GRAVITY
    local effLen = trainLength * 0.85
    local cum = 0.0
    for i = 1, nSegs do
        local s = forwardSegs[i]
        local L = math.max(0.05, s.length or 4.0)
        s.s0 = cum
        cum = cum + L
        s.s1 = cum
        local dy = (s.endY or 0.0) - (s.startY or 0.0)
        s.sinTheta = math.max(-1.0, math.min(1.0, dy / L))
        s.cosTheta = math.sqrt(math.max(0.0, 1.0 - s.sinTheta * s.sinTheta))
        s.invR = (s.bendAngle or 0.0) / L
    end
    local totalArc = cum

    local function segAt(arcPos)
        if arcPos <= 0.0 then return forwardSegs[1] end
        if arcPos >= totalArc then return forwardSegs[nSegs] end
        local lo, hi = 1, nSegs
        while lo < hi do
            local mid = math.floor((lo + hi) * 0.5)
            if forwardSegs[mid].s1 < arcPos then
                lo = mid + 1
            else
                hi = mid
            end
        end
        return forwardSegs[lo]
    end

    local nPts = 5
    local v = SpeedSim.DEFAULT_STATION_SPEED
    if forwardSegs[1].kind == "station" then
        v = math.max(1.5, forwardSegs[1].stationExitSpeed or SpeedSim.DEFAULT_STATION_SPEED)
    end

    local sPos = 0.0
    local ds = 0.35
    local iter = 0
    while sPos < totalArc and iter < 40000 do
        local step = math.min(ds, totalArc - sPos)
        local sMid = sPos + 0.5 * step

        local sinSum = 0.0
        local gMagSum = 0.0
        local launchAccelSum = 0.0
        local launchTargetMax = nil
        local launchCount = 0
        local brakeDecelSum = 0.0
        local brakeMinTarget = nil
        local liftFloorV = nil
        local driveFloorV = nil
        local stationExitV = nil

        for k = 1, nPts do
            local off = -0.5 * effLen + (k - 0.5) * (effLen / nPts)
            local pArc = sMid + off
            local seg = segAt(pArc)
            sinSum = sinSum + seg.sinTheta
            local gCent = (v * v * seg.invR) / g
            gMagSum = gMagSum + math.sqrt(seg.cosTheta * seg.cosTheta + gCent * gCent)

            if seg.kind == "station" then
                stationExitV = math.max(stationExitV or 0.0, seg.stationExitSpeed or SpeedSim.DEFAULT_STATION_SPEED)
            elseif seg.kind == "lift" then
                local lv = math.max(1.5, seg.liftSpeed or SpeedSim.DEFAULT_LIFT_SPEED)
                if liftFloorV == nil or lv > liftFloorV then liftFloorV = lv end
            elseif seg.kind == "drive" then
                local dv = math.max(1.5, seg.ecsSpeed or 4.0)
                if driveFloorV == nil or dv > driveFloorV then driveFloorV = dv end
            elseif seg.kind == "launch" then
                local relProp = math.max(0.1, math.min(1.0, seg.releaseProportion or 1.0))
                local localFrac = (pArc - seg.s0) / math.max(0.05, seg.s1 - seg.s0)
                if localFrac <= relProp then
                    launchCount = launchCount + 1
                    launchAccelSum = launchAccelSum + math.max(0.5, seg.boosterAccel or SpeedSim.DEFAULT_LAUNCH_ACCEL)
                    local tv = math.max(2.0, seg.boosterMaxSpeed or SpeedSim.DEFAULT_LAUNCH_SPEED)
                    if launchTargetMax == nil or tv > launchTargetMax then launchTargetMax = tv end
                end
            elseif seg.kind == "brake" then
                brakeDecelSum = brakeDecelSum + math.max(0.5, seg.brakeDecel or SpeedSim.DEFAULT_BRAKE_DECEL)
                local bv = math.max(1.5, seg.brakeMinSpeed or 4.0)
                if brakeMinTarget == nil or bv < brakeMinTarget then brakeMinTarget = bv end
            end
        end

        local avgSin = sinSum / nPts
        local avgGMag = gMagSum / nPts

        if stationExitV ~= nil and sMid <= forwardSegs[1].s1 then
            v = stationExitV
        else
            local midSeg = segAt(sMid)
            local aNet = -g * avgSin
            if midSeg.kind == "launch" and launchCount > 0 and launchTargetMax ~= nil and v < launchTargetMax then
                -- PC2 applies full BoosterAcceleration while the train midpoint is on the launch track
                local aLaunch = launchAccelSum / launchCount
                aNet = aNet + aLaunch
                local vSq = v * v + 2.0 * aNet * step
                local vNext = (vSq > 1.0) and math.sqrt(vSq) or 1.0
                if vNext > launchTargetMax then
                    vNext = launchTargetMax
                end
                v = vNext
            elseif midSeg.kind == "brake" then
                -- Apply full brake deceleration while the train midpoint is on the trim/block brake
                local drag = dragAccel(v, frictionParam, avgGMag)
                aNet = aNet - drag
                local targetMinV = math.max(1.5, midSeg.brakeMinSpeed or 4.0)
                local decel = math.max(
                    0.5,
                    midSeg.brakeDecel or (midSeg.isBlockBrake and 10.0 or SpeedSim.DEFAULT_BRAKE_DECEL)
                )
                if v > targetMinV then
                    local vSq = v * v + 2.0 * (aNet - decel) * step
                    local vNext = (vSq > 1.0) and math.sqrt(vSq) or 1.0
                    if vNext < targetMinV then
                        vNext = targetMinV
                    end
                    v = vNext
                elseif midSeg.isBlockBrake then
                    -- Block sections have drive tyres that maintain at least targetMinV
                    v = targetMinV
                else
                    local vSq = v * v + 2.0 * aNet * step
                    v = (vSq > 1.0) and math.sqrt(vSq) or 1.0
                end
            else
                local drag = dragAccel(v, frictionParam, avgGMag)
                aNet = aNet - drag
                local vSq = v * v + 2.0 * aNet * step
                v = (vSq > 1.0) and math.sqrt(vSq) or 1.0
            end

            if liftFloorV ~= nil and v < liftFloorV then
                v = liftFloorV
            end
            if driveFloorV ~= nil and v < driveFloorV then
                v = driveFloorV
            end
        end

        sPos = sPos + step
        iter = iter + 1
    end

    return v
end

--- Simulates speed along the committed coaster track leading up to targetPos AND computes
--- geometric curvature Vertical G at targetPos in a single pass (never re-scanning during drag).
--- Returns: speedMs, chainCount, debugSummary, curvGn, liftTail
function SpeedSim.EstimateSpeedAtPoint(trackHolder, targetPos, fallbackU, frictionValues, trainLength)
    if trackHolder == nil or targetPos == nil then
        return nil, 0, "no track", nil
    end

    local okWhole, wholeSel = pcall(api.track.CreateSelectionOfWholeTrack_CommittedOnly, trackHolder)
    if not okWhole or wholeSel == nil then
        okWhole, wholeSel = pcall(api.track.CreateSelectionOfWholeTrack, trackHolder)
    end
    if not okWhole or wholeSel == nil then
        return nil, 0, "no wholeSel", nil
    end

    local okCount, count = pcall(function() return wholeSel:GetLength() end)
    if not okCount or count == nil or count < 1 then
        return nil, 0, "empty(" .. global.tostring(count) .. ")", nil
    end

    local frictionParam = frictionValues
    if frictionParam == nil then
        local frictionMult = 1.0
        local okFric, enabled, mult = pcall(api.track.GetFrictionMultiplier, trackHolder)
        if okFric and enabled and type(mult) == "number" then
            frictionMult = mult
        end
        frictionParam = frictionMult
    end

    local segs = {}
    for i = 1, count do
        local okSec, sec = pcall(function() return wholeSel:GetSection(i) end)
        if okSec and sec ~= nil then
            local desc = describePC2Section(trackHolder, sec)
            if desc ~= nil then
                segs[#segs + 1] = desc
            end
        end
    end

    if #segs == 0 then
        return nil, 0, "0 endpoints", nil
    end

    -- Walk BACKWARD from targetPos along connected segments (direction-agnostic: whichever
    -- endpoint matches curTarget is that segment's exit, and the opposite endpoint is its entry).
    local chain = {}
    local visited = {}
    local curTarget = targetPos
    local matchTolSq = 0.6 * 0.6

    for _ = 1, #segs do
        local bestIdx = nil
        local bestDistSq = matchTolSq
        local bestEntry = nil
        local bestExit = nil
        local bestFEntry = nil
        local bestFExit = nil

        for i = 1, #segs do
            if not visited[i] then
                local s = segs[i]
                local dEnd = distSq(s.endPos, curTarget)
                if dEnd < bestDistSq then
                    bestDistSq = dEnd
                    bestIdx = i
                    bestEntry = s.startPos
                    bestExit = s.endPos
                    bestFEntry = s.fA
                    bestFExit = s.fB
                end
                local dStart = distSq(s.startPos, curTarget)
                if dStart < bestDistSq then
                    bestDistSq = dStart
                    bestIdx = i
                    bestEntry = s.endPos
                    bestExit = s.startPos
                    bestFEntry = s.fB
                    bestFExit = s.fA
                end
            end
        end

        if bestIdx == nil then
            break
        end

        visited[bestIdx] = true
        local orig = segs[bestIdx]
        local bendAngle = 0.0
        if bestFEntry ~= nil and bestFExit ~= nil then
            local dx = bestExit.x - bestEntry.x
            local dy = bestExit.y - bestEntry.y
            local dz = bestExit.z - bestEntry.z
            local fSx, fSy, fSz = bestFEntry.x, bestFEntry.y, bestFEntry.z
            if (fSx * dx + fSy * dy + fSz * dz) < 0 then fSx, fSy, fSz = -fSx, -fSy, -fSz end
            local fEx, fEy, fEz = bestFExit.x, bestFExit.y, bestFExit.z
            if (fEx * dx + fEy * dy + fEz * dz) < 0 then fEx, fEy, fEz = -fEx, -fEy, -fEz end
            local dDot = math.max(-1.0, math.min(1.0, fSx * fEx + fSy * fEy + fSz * fEz))
            bendAngle = math.acos(dDot)
        end
        -- Orient segment cleanly from entry -> exit along actual traversal direction
        chain[#chain + 1] = {
            entryPos = bestEntry,
            exitPos = bestExit,
            fEntry = bestFEntry,
            fExit = bestFExit,
            bendAngle = bendAngle,
            startY = bestEntry.y,
            endY = bestExit.y,
            length = orig.length,
            kind = orig.kind,
            liftSpeed = orig.liftSpeed,
            boosterMaxSpeed = orig.boosterMaxSpeed,
            boosterAccel = orig.boosterAccel,
            releaseProportion = orig.releaseProportion,
            holdTargetSpeed = orig.holdTargetSpeed,
            brakeMinSpeed = orig.brakeMinSpeed,
            brakeDecel = orig.brakeDecel,
            isBlockBrake = orig.isBlockBrake,
            ecsSpeed = orig.ecsSpeed,
            stationExitSpeed = orig.stationExitSpeed,
        }
        curTarget = bestEntry

        if orig.kind == "station" then
            break
        end
    end

    if #chain == 0 then
        local minD2 = 1e18
        for i = 1, #segs do
            local d1 = distSq(segs[i].startPos, targetPos)
            local d2 = distSq(segs[i].endPos, targetPos)
            if d1 < minD2 then minD2 = d1 end
            if d2 < minD2 then minD2 = d2 end
        end
        return nil, 0, string.format("unmatched(d=%.1fm n=%d)", math.sqrt(minD2), #segs), nil
    end

    local forwardSegs = {}
    local launchCount = 0
    local liftCount = 0
    local lastLaunchMax = nil
    local lastLaunchAccel = nil
    local lastLiftSpeed = nil
    local liftTail = nil
    for i = #chain, 1, -1 do
        local s = chain[i]
        forwardSegs[#forwardSegs + 1] = s
        if s.kind == "launch" then
            launchCount = launchCount + 1
            lastLaunchMax = s.boosterMaxSpeed
            lastLaunchAccel = s.boosterAccel
            liftTail = nil
        elseif s.kind == "lift" then
            liftCount = liftCount + 1
            lastLiftSpeed = s.liftSpeed or SpeedSim.DEFAULT_LIFT_SPEED
            local liftFy = 0.0
            if s.length > 0.01 then
                liftFy = math.max(-1.0, math.min(1.0, ((s.endY or 0.0) - (s.startY or 0.0)) / s.length))
            end
            liftTail = {
                distSinceLift = 0.0,
                liftFy = liftFy,
                liftSpeed = lastLiftSpeed,
            }
        elseif liftTail ~= nil then
            liftTail.distSinceLift = liftTail.distSinceLift + (s.length or 0.0)
        end
    end

    local v = SpeedSim.SimulateChain(forwardSegs, frictionParam, trainLength)

    -- Compute geometric curvature Vertical G from chain[1] (the segment immediately ending at targetPos)
    local curvGn = nil
    local headSeg = chain[1]
    if headSeg ~= nil and headSeg.fEntry ~= nil and headSeg.fExit ~= nil and fallbackU ~= nil and headSeg.length >= 0.5 then
        local dx = headSeg.exitPos.x - headSeg.entryPos.x
        local dy = headSeg.exitPos.y - headSeg.entryPos.y
        local dz = headSeg.exitPos.z - headSeg.entryPos.z
        local function orient(f)
            local fx, fy, fz = f.x, f.y, f.z
            if (fx * dx + fy * dy + fz * dz) < 0 then
                fx, fy, fz = -fx, -fy, -fz
            end
            return fx, fy, fz
        end
        local fSx, fSy, fSz = orient(headSeg.fEntry)
        local fEx, fEy, fEz = orient(headSeg.fExit)
        local scale = (v * v) / headSeg.length
        local ax = (fEx - fSx) * scale
        local ay = (fEy - fSy) * scale
        local az = (fEz - fSz) * scale
        local gN = (ax * fallbackU.x + (ay + SpeedSim.GRAVITY) * fallbackU.y + az * fallbackU.z) / SpeedSim.GRAVITY
        if gN == gN and gN > -4.0 and gN < 7.0 then
            curvGn = gN
        end
    end

    local summary = string.format("%d/%dseg", #chain, #segs)
    if launchCount > 0 then
        summary = summary .. string.format(
            " %dlch(v=%s a=%s)",
            launchCount,
            lastLaunchMax and string.format("%.1f", lastLaunchMax) or "def",
            lastLaunchAccel and string.format("%.1f", lastLaunchAccel) or "def"
        )
    end
    if liftCount > 0 then
        summary = summary .. string.format(
            " %dlift(v=%s)",
            liftCount,
            lastLiftSpeed and string.format("%.1f", lastLiftSpeed) or "def"
        )
    end

    return v, #chain, summary, curvGn, liftTail
end

return SpeedSim
