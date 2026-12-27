local global = _G
---@diagnostic disable-next-line: undefined-field
local api = global.api
local math = global.math
local string = global.string
local type = global.type
local pairs = global.pairs
local ipairs = global.ipairs
local pcall = global.pcall
local require = global.require
local tostring = global.tostring

---@diagnostic disable-next-line: deprecated
local module = global.module

local Mutators = require("Environment.ModuleMutators")
local Vector3 = require("Vector3")
local Quaternion = require("Quaternion")
local HookManager = require("forgeutils.hookmanager")
local UiHookManager = require("forgeutils.uihookmanager")

local Vec3 = require("plancofvd.math.vec3")
local Solver = require("plancofvd.math.solver")
local Sampler = require("plancofvd.math.sampler")
local Heartlines = require("plancofvd.heartlines")
local Gizmos = require("plancofvd.gizmos")
local Friction = require("plancofvd.friction")
local SpeedSim = require("plancofvd.speedsim")
local Telemetry = require("plancofvd.telemetry")
local DisplayLine = require("plancofvd.displayline")
local PlanCoFVDUI = require("plancofvd.ui")

local logger = require("forgeutils.logger").Get("PlanCoFVDManager", "INFO")

---@class PlanCoFVDManager
local PlanCoFVDManager = module(..., Mutators.Manager())

PlanCoFVDManager.staticSelf = nil
PlanCoFVDManager.context = nil
PlanCoFVDManager.overlayUI = nil
PlanCoFVDManager.displayLine = nil
PlanCoFVDManager.trackEditMode = nil
PlanCoFVDManager.trackEntityTransform = nil
PlanCoFVDManager.editingTrackEnd = false

-- User-controlled settings
PlanCoFVDManager.enabled = false
PlanCoFVDManager.pitchMode = Solver.AXIS_FORCE
PlanCoFVDManager.yawMode = Solver.AXIS_FORCE
PlanCoFVDManager.rollMode = Solver.ROLL_QUARTIC_WORLD
PlanCoFVDManager.heartlineAuto = true
PlanCoFVDManager.defaultHeartline = Heartlines.DEFAULT
PlanCoFVDManager.heartline = Heartlines.DEFAULT
PlanCoFVDManager.autoSpeed = true
PlanCoFVDManager.entrySpeed = 20.0
PlanCoFVDManager.segmentLength = 4.0

-- Build-head continuity state (no ripple-edit; carries forward section-by-section)
-- Persisted per coaster entity ID across Track Editor exit/re-entry for the session.
PlanCoFVDManager.headState = {
    gN = 1.0,
    gL = 0.0,
    rollRate = 0.0,
    speed = 20.0,
    lastEndPos = nil,
}
PlanCoFVDManager.currentTrackKey = nil
PlanCoFVDManager.committedNodesByTrack = {}
PlanCoFVDManager.pieceGroupsByTrack = {}
PlanCoFVDManager.committedNodes = {}
-- Tracks baked multi-segment PlanCoFVD pieces so Delete removes all segments of a piece at once
PlanCoFVDManager.pieceGroups = {}
PlanCoFVDManager.lastSpeedCache = nil
PlanCoFVDManager.frictionValues = nil
PlanCoFVDManager.trainLength = 0.0
PlanCoFVDManager.currentTrackHolder = nil
PlanCoFVDManager.isWaterSlide = false
PlanCoFVDManager.elementSuspended = false
PlanCoFVDManager.lastCheckedElemName = nil
PlanCoFVDManager.lastElemAllowed = true
PlanCoFVDManager.telemetry = nil
PlanCoFVDManager.pendingResetPeaks = false
PlanCoFVDManager.inRideCam = false
PlanCoFVDManager.rideCamHelper = nil
PlanCoFVDManager.rideCamEntityID = nil
-- Per-ride heartline telemetry injected into PC2's native Test Results menu (UpdateTestingStats)
PlanCoFVDManager.rideTelemetryByID = {}
PlanCoFVDManager.activeTestRideID = nil
PlanCoFVDManager.activeTestRideTTL = 0.0
PlanCoFVDManager.activeTestRideHeartline = nil
-- Captures PC2's initial (nSlope, nCurve, nBank) when landing on a new build-head node
-- so inherited curve/pitch from a banked turn never leaks into lateral/vertical G.
PlanCoFVDManager.nodeBaseline = nil
PlanCoFVDManager.lastLengthM = 10.0
PlanCoFVDManager.pendingRestoreLength = false
PlanCoFVDManager.pendingRefreshRanges = false
PlanCoFVDManager.pendingRestorePiece = nil
PlanCoFVDManager.pendingRecenterAxes = false
PlanCoFVDManager.restoredPiecePos = nil
PlanCoFVDManager.restorePieceData = nil
PlanCoFVDManager.restorePieceTimer = 0.0

-- Cached FVD solution from the most recent StaticBuildEndPoint call
PlanCoFVDManager.cachedPlan = nil
PlanCoFVDManager.pendingDirty = false
PlanCoFVDManager.pendingResetHead = false

local function setDS(key, value)
    if PlanCoFVDManager.context ~= nil then
        api.ui2.SetDataStoreElement(PlanCoFVDManager.context, key, value)
    end
end

local function extractFrameFromJoinPoint(startT)
    local p = startT:GetPos()
    local pos = Vec3.new(p:GetX(), p:GetY(), p:GetZ())

    local fVec = startT:GetF()
    local uVec = startT:GetU()
    local F = Vec3.new(fVec:GetX(), fVec:GetY(), fVec:GetZ())
    local U = Vec3.new(uVec:GetX(), uVec:GetY(), uVec:GetZ())
    -- Cobra right-handed basis: F x R = U  ==>  R = U x F
    local R = Vec3.cross(U, F)
    F, R, U = Vec3.orthonormalize(F, R)

    return pos, F, R, U
end

local function isFinite(x)
    return type(x) == "number" and x == x and math.abs(x) < 1e6
end

local function sampleToJoinPoint(pt)
    if pt == nil or pt.spinePos == nil or pt.F == nil or pt.R == nil then
        return nil
    end
    if not (isFinite(pt.spinePos.x) and isFinite(pt.spinePos.y) and isFinite(pt.spinePos.z)
        and isFinite(pt.F.x) and isFinite(pt.F.y) and isFinite(pt.F.z)
        and isFinite(pt.R.x) and isFinite(pt.R.y) and isFinite(pt.R.z))
    then
        return nil
    end
    local fV = Vector3:new(pt.F.x, pt.F.y, pt.F.z)
    local rV = Vector3:new(pt.R.x, pt.R.y, pt.R.z)
    local q = Quaternion.FromFR(fV, rV)
    local posV = Vector3:new(pt.spinePos.x, pt.spinePos.y, pt.spinePos.z)
    return api.track.CreateJoinPoint(posV, q:ToYawPitchRoll(), 0)
end

local function roundTo(val, decimals)
    local mult = 10 ^ (decimals or 2)
    return math.floor(val * mult + 0.5) / mult
end

local function patchWidgetItem(item, plan, rollMode, indexHint)
    if type(item) ~= "table" or plan == nil or plan.mapped == nil then
        return
    end
    local icon = item.icon
    local id = item.id or item.sID
    local m = plan.mapped

    local isHoriz = (icon == "widgetHorizontal" or id == "horizontal" or indexHint == 1)
    local isBank = (icon == "widgetBank" or id == "bank" or indexHint == 2)
    local isVert = (icon == "widgetVertical" or id == "vertical" or indexHint == 3)
    local isLen = (icon == "widgetLength" or id == "length" or indexHint == 4)

    -- CoasterWidgets.js expects numeric `value`; unit="none" removes degrees/feet suffix.
    -- Our JS hook (plancofvd_widgethook.js) renders the exact "%.1f g" / "%.1f s" labels.
    if isVert then
        item.unit = "none"
        item.value = roundTo(m.endGn, 2)
    elseif isHoriz then
        item.unit = "none"
        item.value = roundTo(m.endGl, 2)
    elseif isLen then
        item.unit = "none"
        item.value = roundTo(m.duration, 2)
    elseif isBank then
        local deg = math.deg(plan.displayRollRad or m.rollValue or 0.0)
        if rollMode == Solver.ROLL_CUBIC_RATE then
            item.unit = "none"
            item.value = roundTo(deg, 1)
        else
            item.unit = "degrees"
            item.value = roundTo(deg, 1)
        end
    end
end

local NON_STANDARD_ELEMENT_PATTERNS = {
    "station",
    "lift",
    "chain",
    "cable",
    "elevator",
    "launch",
    "boost",
    "lsm",
    "lim",
    "hydraulic",
    "catapult",
    "brake",
    "block",
    "trim",
    "holding",
    "drive",
    "tyre",
    "tire",
    "switch",
    "transfer",
    "turntable",
    "tilt",
    "droptrack",
    "drop_track",
    "special",
    "flume",
    "slide",
    "splash",
}

local function isElementAllowedForPlanCoFVD(mgr, elemNameOverride)
    if mgr == nil or mgr.trackEditMode == nil then
        return false
    end
    if mgr.isWaterSlide then
        return false
    end

    local elemName = elemNameOverride
    if elemName == nil and mgr.trackEditMode.tEditValues ~= nil then
        elemName = mgr.trackEditMode.tEditValues.sElementName
    end
    if type(elemName) ~= "string" or elemName == "" then
        return true
    end

    -- Return cached result when element name hasn't changed (avoids calling C++ track APIs at 60Hz)
    if elemNameOverride == nil and mgr.lastCheckedElemName == elemName then
        return mgr.lastElemAllowed
    end

    local allowed = true
    -- Check PC2's own station / flexible element APIs when trackHolder is available
    if mgr.currentTrackHolder ~= nil and api ~= nil and api.track ~= nil then
        local okSt, isSt = pcall(api.track.IsStationElement, mgr.currentTrackHolder, elemName)
        if okSt and isSt then
            allowed = false
        end
        if allowed then
            local okFlex, isFlex = pcall(api.track.IsFlexibleElement, mgr.currentTrackHolder, elemName)
            if okFlex and isFlex == false then
                allowed = false
            end
        end
    end

    if allowed then
        local lower = string.lower(elemName)
        for i = 1, #NON_STANDARD_ELEMENT_PATTERNS do
            if string.find(lower, NON_STANDARD_ELEMENT_PATTERNS[i], 1, true) then
                allowed = false
                break
            end
        end
    end

    if elemNameOverride == nil then
        mgr.lastCheckedElemName = elemName
        mgr.lastElemAllowed = allowed
    end
    return allowed
end

local function isActivelyAdding(mgr, elemNameOverride)
    if mgr == nil or not mgr.enabled then
        return false
    end
    if not isElementAllowedForPlanCoFVD(mgr, elemNameOverride) then
        return false
    end
    if mgr.trackEditMode ~= nil and mgr.trackEditMode.tActiveData ~= nil then
        local ok, adding = pcall(function()
            return mgr.trackEditMode.tActiveData:IsAddingAfterSelection()
        end)
        if ok then
            mgr.editingTrackEnd = (adding == true)
            return mgr.editingTrackEnd
        end
    end
    return mgr.editingTrackEnd
end

local function wideLimitsForParam(nParam, currentMax)
    local isDeg = (type(currentMax) == "number" and math.abs(currentMax) > 10.0)
    if nParam == api.track.TrackParam_SlopeRange then
        local lim = isDeg and 180.0 or math.pi
        return -lim, lim
    elseif nParam == api.track.TrackParam_CurveRange then
        local lim = isDeg and 90.0 or (math.pi * 0.5)
        return -lim, lim
    elseif nParam == api.track.TrackParam_BankingRange then
        local lim = isDeg and 360.0 or (math.pi * 2.0)
        return -lim, lim
    elseif nParam == api.track.TrackParam_LengthRange then
        return 1.0, 60.0
    end
    return nil, nil
end

local function widenEditableValue(editable, nParam)
    if editable == nil then
        return
    end
    local curMax = editable.nMax
    if curMax == nil and editable.GetMax then
        curMax = editable:GetMax()
    end
    local lo, hi = wideLimitsForParam(nParam, curMax)
    if lo ~= nil and hi ~= nil then
        if editable.ChangeRange then
            editable:ChangeRange(lo, hi)
        end
        editable.nMin = lo
        editable.nMax = hi
    end
    if editable.ClearClampRange then
        editable:ClearClampRange()
    end
    if lo ~= nil and hi ~= nil then
        editable.nTempMin = lo
        editable.nTempMax = hi
    end
end

local function applyWideClampRanges(trackEditMode)
    if trackEditMode == nil or trackEditMode.tEditValues == nil then
        return
    end
    local ev = trackEditMode.tEditValues
    pcall(function()
        widenEditableValue(ev.Slope, api.track.TrackParam_SlopeRange)
        widenEditableValue(ev.Curve, api.track.TrackParam_CurveRange)
        widenEditableValue(ev.Bank, api.track.TrackParam_BankingRange)
        widenEditableValue(ev.Length, api.track.TrackParam_LengthRange)
        if type(ev.tTrackParams) == "table" then
            widenEditableValue(ev.tTrackParams[api.track.TrackParam_SlopeRange], api.track.TrackParam_SlopeRange)
            widenEditableValue(ev.tTrackParams[api.track.TrackParam_CurveRange], api.track.TrackParam_CurveRange)
            widenEditableValue(ev.tTrackParams[api.track.TrackParam_BankingRange], api.track.TrackParam_BankingRange)
            widenEditableValue(ev.tTrackParams[api.track.TrackParam_LengthRange], api.track.TrackParam_LengthRange)
        end
    end)
end

function PlanCoFVDManager.SetupHooks()
    logger:Info("Registering ForgeUtils Track Editor hooks...")

    -- Inject JS formatter into CoasterWidgets so handles display "g" and "sec"
    UiHookManager:AddImportHook("CoasterWidgets", "/js/plancofvd_widgethook.js")

    -- Block tight SetClampRange calls on the 4 coaster gizmo EditableValues while PlanCoFVD Mode is active
    -- and currently on an allowed standard track element.
    HookManager:AddHook(
        "Helpers.EditableValue",
        "SetClampRange",
        function(originalMethod, slf, _nMin, _nMax)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr ~= nil and mgr.enabled and isElementAllowedForPlanCoFVD(mgr)
                and mgr.trackEditMode ~= nil and mgr.trackEditMode.tEditValues ~= nil
            then
                local ev = mgr.trackEditMode.tEditValues
                if slf == ev.Slope or slf == ev.Curve or slf == ev.Bank or slf == ev.Length then
                    if slf.ClearClampRange then
                        return slf:ClearClampRange()
                    end
                    return
                end
            end
            return originalMethod(slf, _nMin, _nMax)
        end
    )

    -- Override TrackEditMode:SetTrackParamClampRanges (which clamps Slope/Bank/Curve to
    -- nMaxSlopeDelta / nMaxBankDelta after Delete, Commit, and Selection) while PlanCoFVD is active!
    HookManager:AddHook(
        "Editors.Track.TrackEditMode",
        "SetTrackParamClampRanges",
        function(originalMethod, slf, ...)
            local ret = originalMethod(slf, ...)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr ~= nil and mgr.enabled and isElementAllowedForPlanCoFVD(mgr) then
                applyWideClampRanges(slf)
            end
            return ret
        end
    )

    -- Widen Pitch/Yaw/Roll/Length handle ranges while PlanCoFVD Mode is active on standard track
    HookManager:AddHook(
        "Editors.Track.TrackEditValues",
        "LookupElementParamsInDatabase",
        function(originalMethod, slf, _sElementName, _sLooseRestrictionOption)
            local tParams = originalMethod(slf, _sElementName, _sLooseRestrictionOption)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr == nil or not mgr.enabled or not isElementAllowedForPlanCoFVD(mgr, _sElementName) or type(tParams) ~= "table" then
                return tParams
            end

            -- Return a shallow copy with unit-safe widened ranges so tCachedTrackParams stays pristine
            local tCopy = {}
            for k, v in pairs(tParams) do
                if type(v) == "table" then
                    local lo, hi = wideLimitsForParam(k, v.nMax)
                    if lo ~= nil and hi ~= nil then
                        local entryCopy = {}
                        for ek, ev in pairs(v) do
                            entryCopy[ek] = ev
                        end
                        entryCopy.nMin = lo
                        entryCopy.nMax = hi
                        tCopy[k] = entryCopy
                    else
                        tCopy[k] = v
                    end
                else
                    tCopy[k] = v
                end
            end
            return tCopy
        end
    )

    -- Override 3D handle readouts (G-force, seconds, roll mode units) while in PlanCoFVD Mode
    HookManager:AddHook(
        "UI.CoasterWidgetsUI",
        "SetWidgets",
        function(originalMethod, slf, _tItems)
            local mgr = PlanCoFVDManager.staticSelf
            if isActivelyAdding(mgr) and type(_tItems) == "table" then
                local plan = mgr.cachedPlan or {
                    mapped = {
                        endGn = mgr.headState.gN,
                        endGl = mgr.headState.gL,
                        rollValue = 0.0,
                        duration = 1.0,
                    },
                }
                for i = 1, 4 do
                    if _tItems[i] ~= nil then
                        patchWidgetItem(_tItems[i], plan, mgr.rollMode, i)
                    end
                end
            end
            return originalMethod(slf, _tItems)
        end
    )

    HookManager:AddHook(
        "UI.CoasterWidgetsUI",
        "UpdateWidget",
        function(originalMethod, slf, _tItem)
            local mgr = PlanCoFVDManager.staticSelf
            if isActivelyAdding(mgr) and type(_tItem) == "table" then
                local plan = mgr.cachedPlan or {
                    mapped = {
                        endGn = mgr.headState.gN,
                        endGl = mgr.headState.gL,
                        rollValue = 0.0,
                        duration = 1.0,
                    },
                }
                patchWidgetItem(_tItem, plan, mgr.rollMode, _tItem.nIndex)
            end
            return originalMethod(slf, _tItem)
        end
    )

    -- Track Edit Mode enter
    HookManager:AddHook(
        "Editors.Track.TrackEditMode",
        "TransitionIn",
        function(originalMethod, slf, _startTrack, _startSelection, _bDontRequestTrainRespawn)
            originalMethod(slf, _startTrack, _startSelection, _bDontRequestTrainRespawn)
            if PlanCoFVDManager.staticSelf then
                PlanCoFVDManager.staticSelf:OnEnterTrackEdit(slf)
            end
        end
    )

    -- Track Edit Mode exit
    HookManager:AddHook(
        "Editors.Track.TrackEditMode",
        "Shutdown",
        function(originalMethod, slf)
            originalMethod(slf)
            if PlanCoFVDManager.staticSelf then
                PlanCoFVDManager.staticSelf:OnExitTrackEdit()
            end
        end
    )

    -- Inject heartline-compensated Vertical & Lateral G-forces (live + peaks) into PC2's native Test Results menu!
    HookManager:AddHook(
        "Components.UI.DataStore.RideDatastoreHelper",
        "UpdateTestingStats",
        function(originalMethod, _nRideEntityID, _tRideData, _nStationEntityID, _bIsStation, _tStationStats, _bFullUpdate, _tWorldAPIs)
            local ret = originalMethod(_nRideEntityID, _tRideData, _nStationEntityID, _bIsStation, _tStationStats, _bFullUpdate, _tWorldAPIs)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr ~= nil and _nRideEntityID ~= nil and type(_tRideData) == "table" then
                pcall(mgr.InjectHeartlineIntoNativeTestUI, mgr, _nRideEntityID, _tRideData, _nStationEntityID)
            end
            return ret
        end
    )

local function applyRestoredPieceToEditValues(mgr, ev, piece)
    if mgr == nil or ev == nil or piece == nil then
        return
    end
    if piece.rollMode ~= nil then
        mgr.rollMode = piece.rollMode
        setDS("rollMode", mgr.rollMode)
    end
    if piece.pitchMode ~= nil then
        mgr.pitchMode = piece.pitchMode
        setDS("pitchMode", mgr.pitchMode)
    end
    if piece.yawMode ~= nil then
        mgr.yawMode = piece.yawMode
        setDS("yawMode", mgr.yawMode)
    end

    -- Center Slope & Curve at 0 so Pitch/Yaw always have full symmetric +/-9g / +/-4.5g travel
    -- regardless of how steep the previous piece ended!
    local baseSlope = 0.0
    local baseCurve = 0.0
    local baseBank = 0.0
    pcall(function()
        if ev.Bank and ev.Bank.GetValue then baseBank = ev.Bank:GetValue() end
    end)

    local baseline = {
        pos = piece.startPos,
        slope = baseSlope,
        curve = baseCurve,
        bank = baseBank,
        worldPitch = piece.startWorldPitch or 0.0,
        worldYaw = piece.startWorldYaw or 0.0,
    }
    mgr.nodeBaseline = baseline
    mgr.restoredPiecePos = piece.startPos
    mgr.pendingRecenterAxes = false

    local handles = Gizmos.UnmapToHandleData(
        {
            endGn = piece.endGn,
            endGl = piece.endGl,
            targetPitch = piece.targetPitch,
            targetYaw = piece.targetYaw,
            rollValue = piece.rollValue,
            duration = piece.duration,
        },
        baseline,
        piece.rollMode,
        {
            gN = piece.startGn,
            gL = piece.startGl,
            rollRate = piece.startRollRate,
        },
        piece.pitchMode,
        piece.yawMode
    )

    pcall(function()
        if ev.sElementName ~= nil then
            ev:SetTrackParamsRangesForElement(ev.sElementName)
        end
        applyWideClampRanges(mgr.trackEditMode)
        ev:SetTrackParam(api.track.TrackParam_LengthRange, handles.nLength)
        ev:UpdateLiveTrackParam(api.track.TrackParam_LengthRange, handles.nLength)
        ev:SetTrackParam(api.track.TrackParam_SlopeRange, handles.nSlope)
        ev:UpdateLiveTrackParam(api.track.TrackParam_SlopeRange, handles.nSlope)
        ev:SetTrackParam(api.track.TrackParam_CurveRange, handles.nCurve)
        ev:UpdateLiveTrackParam(api.track.TrackParam_CurveRange, handles.nCurve)
        ev:SetTrackParam(api.track.TrackParam_BankingRange, handles.nBank)
        ev:UpdateLiveTrackParam(api.track.TrackParam_BankingRange, handles.nBank)
    end)
end

    -- Whenever PC2 copies parameters from the selected 4m segment (after Delete, Commit, or selection),
    -- either restore the exact deleted PlanCoFVD piece's handles OR reset Length to 10.0m (1.0 sec)!
    HookManager:AddHook(
        "Editors.Track.TrackEditValues",
        "SetTrackParamsFromSection",
        function(originalMethod, slf, _section)
            local ret = originalMethod(slf, _section)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr ~= nil and mgr.enabled and isElementAllowedForPlanCoFVD(mgr, slf.sElementName) then
                if mgr.pendingRestorePiece ~= nil then
                    local piece = mgr.pendingRestorePiece
                    mgr.pendingRestorePiece = nil
                    mgr.pendingRestoreLength = false
                    mgr.restorePieceData = piece
                    mgr.restorePieceTimer = 0.35
                    applyRestoredPieceToEditValues(mgr, slf, piece)
                elseif mgr.restorePieceData ~= nil and mgr.restorePieceTimer > 0.0 then
                    -- PC2 often invokes SetTrackParamsFromSection a second time right after async Delete finishes;
                    -- keep re-applying the restored piece instead of snapping back to 1.0s neutral!
                    applyRestoredPieceToEditValues(mgr, slf, mgr.restorePieceData)
                else
                    pcall(function()
                        if slf.sElementName ~= nil then
                            slf:SetTrackParamsRangesForElement(slf.sElementName)
                        end
                        applyWideClampRanges(mgr.trackEditMode)
                        -- Re-center Slope & Curve at 0 so every new PlanCoFVD piece has full +/-9g range
                        -- even on steep climbs/drops where startSlope is near +/-90 deg!
                        slf:SetTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                        slf:UpdateLiveTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                        slf:SetTrackParam(api.track.TrackParam_CurveRange, 0.0)
                        slf:UpdateLiveTrackParam(api.track.TrackParam_CurveRange, 0.0)
                        slf:SetTrackParam(api.track.TrackParam_LengthRange, 10.0)
                        slf:UpdateLiveTrackParam(api.track.TrackParam_LengthRange, 10.0)
                    end)
                    mgr.nodeBaseline = nil
                end
                mgr.pendingDirty = true
            end
            return ret
        end
    )

    -- Primary FVD solver hook: computes the trajectory from the 4 native handles
    HookManager:AddHook(
        "Editors.Track.TrackEditValues",
        "StaticBuildEndPoint",
        function(originalMethod, startT, tData)
            local mgr = PlanCoFVDManager.staticSelf
            if not isActivelyAdding(mgr) then
                return originalMethod(startT, tData)
            end

            local ok, result = pcall(mgr.ComputeEndPoint, mgr, startT, tData)
            if ok and result ~= nil then
                return result
            else
                if not ok then
                    logger:Warn("ComputeEndPoint error: " .. tostring(result))
                end
                mgr.cachedPlan = nil
                return originalMethod(startT, tData)
            end
        end
    )

    -- Multi-segment preview & atomic undo bake hooks (both standard and lead-in banking)
    -- IMPORTANT: Never call selectionObj:BeginPreview() inside pcall, because BeginPreview
    -- yields on the TrackEditMode coroutine! Only wrap non-yielding CreateSelection in pcall.
    local function tryBuildSelections(mgr, slf, startT, elementName, editValues, plan)
        local ok, result = pcall(
            mgr.CreateMultiSegmentSelections,
            mgr,
            slf,
            startT,
            elementName,
            editValues,
            plan
        )
        if not ok then
            setDS("statusText", "Fallback: " .. tostring(result))
            logger:Warn("CreateMultiSegmentSelections error: " .. tostring(result))
            return nil
        end
        return result
    end

    local function submitMultiSegmentPreview(slf, tSelections, elementName, totalLength)
        slf.newSelection = tSelections[#tSelections]
        slf.bPreviewReversed = false
        local bTunnelling = slf.bTunnelling or false
        local tTelemetryData = {
            elementname = elementName,
            length = totalLength,
        }
        slf:BeginPreview(function(changelist)
            for _, seg in ipairs(tSelections) do
                api.track.AddSelection(changelist, seg, api.track.PreviewAdd, bTunnelling, false, true)
            end
            return tSelections[#tSelections], 0
        end, tTelemetryData)
    end

    local function tryMultiSegmentHook(originalMethod, slf, startT, endT, elementName, _editValues, _bReversed)
        local mgr = PlanCoFVDManager.staticSelf
        if not isActivelyAdding(mgr, elementName) or _bReversed then
            return originalMethod(slf, startT, endT, elementName, _editValues, _bReversed)
        end

        local plan = mgr.cachedPlan
        if plan == nil or plan.joinPoints == nil or #plan.joinPoints < 3 then
            setDS("statusText", "Single segment")
            return originalMethod(slf, startT, endT, elementName, _editValues, _bReversed)
        end

        -- Verify this preview matches our cached startT
        local sp = startT:GetPos()
        local dx = sp:GetX() - plan.startPos.x
        local dy = sp:GetY() - plan.startPos.y
        local dz = sp:GetZ() - plan.startPos.z
        if (dx * dx + dy * dy + dz * dz) > 0.25 then
            return originalMethod(slf, startT, endT, elementName, _editValues, _bReversed)
        end

        local tSelections = tryBuildSelections(mgr, slf, startT, elementName, _editValues, plan)
        if tSelections ~= nil and #tSelections >= 2 then
            submitMultiSegmentPreview(slf, tSelections, elementName, plan.endState.totalLength)
            return
        end

        return originalMethod(slf, startT, endT, elementName, _editValues, _bReversed)
    end

    HookManager:AddHook(
        "Editors.Track.TrackEditSelection",
        "BuildSectionPreview",
        tryMultiSegmentHook
    )

    HookManager:AddHook(
        "Editors.Track.TrackEditSelection",
        "BuildSectionModifyingLeadInPreview",
        function(originalMethod, slf, startT, splineStartT, endT, elementName, _editValues, _bReversed)
            local mgr = PlanCoFVDManager.staticSelf
            if isActivelyAdding(mgr, elementName) and not _bReversed then
                local plan = mgr.cachedPlan
                if plan ~= nil and plan.joinPoints ~= nil and #plan.joinPoints >= 3 then
                    local tSelections = tryBuildSelections(mgr, slf, startT, elementName, _editValues, plan)
                    if tSelections ~= nil and #tSelections >= 2 then
                        submitMultiSegmentPreview(slf, tSelections, elementName, plan.endState.totalLength)
                        return
                    end
                end
            end
            return originalMethod(slf, startT, splineStartT, endT, elementName, _editValues, _bReversed)
        end
    )

    -- Advance build-head state BEFORE original CommitPreview runs so if PC2 immediately
    -- builds the next section's preview inside CommitPreview, it already sees the new headState!
    HookManager:AddHook(
        "Editors.Track.TrackEditSelection",
        "CommitPreview",
        function(originalMethod, slf)
            local mgr = PlanCoFVDManager.staticSelf
            local committedPlan = (mgr and mgr.enabled) and mgr.cachedPlan or nil
            if committedPlan ~= nil then
                mgr:OnSectionCommitted(committedPlan)
            end
            return originalMethod(slf)
        end
    )

    -- Expand DeleteSelection to delete all segments belonging to the selected PlanCoFVD piece
    -- and immediately trigger a fresh 1.0 sec PlanCoFVD preview rebuild.
    HookManager:AddHook(
        "Editors.Track.TrackEditSelection",
        "DeleteSelection",
        function(originalMethod, slf)
            local mgr = PlanCoFVDManager.staticSelf
            if mgr ~= nil then
                local ok, err = pcall(mgr.ExpandSelectionToPlanCoFVDGroup, mgr, slf)
                if not ok then
                    logger:Warn("ExpandSelectionToPlanCoFVDGroup error: " .. tostring(err))
                end
                mgr.lastSpeedCache = nil
                mgr.nodeBaseline = nil
                mgr.cachedPlan = nil
                if mgr.enabled then
                    if mgr.pendingRestorePiece == nil then
                        mgr.pendingRestoreLength = true
                    end
                    mgr.pendingDirty = true
                end
            end
            return originalMethod(slf)
        end
    )

    logger:Info("PlanCoFVD hooks registered.")
end

function PlanCoFVDManager:Init(_tProperties, _tEnvironment)
    logger:Info("PlanCoFVDManager:Init()")
    PlanCoFVDManager.staticSelf = self
end

function PlanCoFVDManager:Activate()
    logger:Info("PlanCoFVDManager:Activate()")
    PlanCoFVDManager.context = api.ui2.GetDataStoreContext("PlanCoFVD")
    self.displayLine = DisplayLine.new()
    self.telemetry = Telemetry.new()

    self:SyncSettingsToUI()

    self.overlayUI = PlanCoFVDUI:new(function()
        logger:Info("PlanCoFVDUI ready")

        self.overlayUI:AddListener_ToggleEnabled(function(val)
            self.enabled = (val == true or val == 1) and not self.isWaterSlide
            setDS("enabled", self.enabled)
            setDS("handlesActive", self.enabled and not self.elementSuspended and not self.isWaterSlide)
            self.pendingRefreshRanges = true
            if self.enabled and not self.elementSuspended then
                self.nodeBaseline = nil
                self.pendingRestoreLength = true
            elseif self.displayLine then
                self.displayLine:ClearPoints()
                self.cachedPlan = nil
            end
            self.pendingDirty = true
        end, nil)

        self.overlayUI:AddListener_RollModeChanged(function(modeStr)
            if modeStr == Solver.ROLL_QUARTIC_DELTA
                or modeStr == Solver.ROLL_QUARTIC_WORLD
                or modeStr == Solver.ROLL_CUBIC_RATE
            then
                self.rollMode = modeStr
                setDS("rollMode", self.rollMode)
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_PitchModeChanged(function(modeStr)
            if modeStr == Solver.AXIS_FORCE or modeStr == Solver.AXIS_ANGLE then
                self.pitchMode = modeStr
                setDS("pitchMode", self.pitchMode)
                self.pendingRecenterAxes = true
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_YawModeChanged(function(modeStr)
            if modeStr == Solver.AXIS_FORCE or modeStr == Solver.AXIS_ANGLE then
                self.yawMode = modeStr
                setDS("yawMode", self.yawMode)
                self.pendingRecenterAxes = true
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_HeartlineChanged(function(newVal)
            local n = global.tonumber(newVal)
            if n ~= nil then
                self.heartlineAuto = false
                self.heartline = n
                setDS("heartlineAuto", false)
                setDS("heartline", self.heartline)
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_HeartlineAutoChanged(function(isAuto)
            self.heartlineAuto = (isAuto == true or isAuto == 1)
            if self.heartlineAuto then
                self.heartline = self.defaultHeartline
            end
            setDS("heartlineAuto", self.heartlineAuto)
            setDS("heartline", self.heartline)
            self.pendingDirty = true
        end, nil)

        self.overlayUI:AddListener_EntrySpeedChanged(function(newVal)
            local n = global.tonumber(newVal)
            if n ~= nil then
                self.autoSpeed = false
                self.entrySpeed = math.max(2.0, math.min(80.0, n))
                self.headState.speed = self.entrySpeed
                setDS("autoSpeed", false)
                setDS("entrySpeed", self.entrySpeed)
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_AutoSpeedChanged(function(isAuto)
            self.autoSpeed = (isAuto == true or isAuto == 1)
            self.lastSpeedCache = nil
            setDS("autoSpeed", self.autoSpeed)
            self.pendingDirty = true
        end, nil)

        self.overlayUI:AddListener_SegmentLengthChanged(function(newVal)
            local n = global.tonumber(newVal)
            if n ~= nil then
                self.segmentLength = math.max(2.0, math.min(8.0, n))
                setDS("segmentLength", self.segmentLength)
                self.pendingDirty = true
            end
        end, nil)

        self.overlayUI:AddListener_ResetHeadRequested(function()
            self.pendingResetHead = true
        end, nil)

        self.overlayUI:AddListener_ResetPeaksRequested(function()
            self.pendingResetPeaks = true
        end, nil)

        self.overlayUI:AddListener_TelemetryCarChanged(function(carMode)
            if self.telemetry then
                self.telemetry:SetCarMode(carMode)
                setDS("liveCarMode", self.telemetry.carMode)
            end
        end, nil)

        self:SyncSettingsToUI()
    end)
end

function PlanCoFVDManager:SyncSettingsToUI()
    setDS("enabled", self.enabled)
    setDS("handlesActive", self.enabled and not self.elementSuspended and not self.isWaterSlide)
    setDS("elementSuspended", self.elementSuspended)
    setDS("pitchMode", self.pitchMode)
    setDS("yawMode", self.yawMode)
    setDS("rollMode", self.rollMode)
    setDS("heartlineAuto", self.heartlineAuto)
    setDS("heartline", self.heartline)
    setDS("defaultHeartline", self.defaultHeartline)
    setDS("autoSpeed", self.autoSpeed)
    setDS("entrySpeed", self.entrySpeed)
    setDS("segmentLength", self.segmentLength)
    setDS("startGn", self.headState.gN)
    setDS("endGn", 1.0)
    setDS("startGl", self.headState.gL)
    setDS("endGl", 0.0)
    setDS("pitchDisplay", 0.0)
    setDS("yawDisplay", 0.0)
    setDS("rollDisplay", 0.0)
    setDS("duration", 1.0)
    setDS("sectionLength", 0.0)
    setDS("exitSpeed", self.entrySpeed)
    setDS("segmentCount", 0)
    setDS("stalled", false)
    setDS("statusText", "Ready")
    setDS("uiMode", self.inRideCam and "ridecam" or "editor")
    setDS("liveActive", false)
    setDS("liveCarMode", (self.telemetry and self.telemetry.carMode) or Telemetry.CAR_MID)
    setDS("liveVertG", 1.0)
    setDS("liveLatG", 0.0)
    setDS("liveSpeed", 0.0)
    setDS("liveMaxVertG", 1.0)
    setDS("liveMinVertG", 1.0)
    setDS("liveMaxLatG", 0.0)
    setDS("liveMaxSpeed", 0.0)
end

function PlanCoFVDManager:FindCommittedNodeState(pos)
    local nodes = self.committedNodes
    for i = #nodes, 1, -1 do
        local entry = nodes[i]
        if Vec3.len(Vec3.sub(pos, entry.pos)) < 1.5 then
            return entry
        end
    end
    return nil
end

function PlanCoFVDManager:ResetBuildHead()
    self.headState = {
        gN = 1.0,
        gL = 0.0,
        rollRate = 0.0,
        speed = self.entrySpeed,
        lastEndPos = nil,
    }
    self.committedNodes = {}
    if self.currentTrackKey ~= nil then
        self.committedNodesByTrack[self.currentTrackKey] = self.committedNodes
    end
    self.lastSpeedCache = nil
    self.nodeBaseline = nil
    setDS("startGn", 1.0)
    setDS("startGl", 0.0)
    self.pendingDirty = true
end

local function posDistSq(a, b)
    local dx = a.x - b.x
    local dy = a.y - b.y
    local dz = a.z - b.z
    return dx * dx + dy * dy + dz * dz
end

--- If the currently selected track piece belongs to a baked multi-segment PlanCoFVD piece,
--- expands selectionObj.selection to include every segment of that piece before DeleteSelection runs.
function PlanCoFVDManager:ExpandSelectionToPlanCoFVDGroup(selectionObj)
    if selectionObj == nil or selectionObj.selection == nil or selectionObj.track == nil then
        return
    end
    if #self.pieceGroups == 0 then
        return
    end

    local okLen, selLen = pcall(function() return selectionObj.selection:GetLength() end)
    if not okLen or selLen ~= 1 then
        return
    end

    local okSec, selSec = pcall(function() return selectionObj.selection:GetSection(1) end)
    if not okSec or selSec == nil then
        return
    end

    local selStart, selEnd = SpeedSim.GetSectionEndpoints(selSec)
    if selStart == nil or selEnd == nil then
        return
    end

    local function endpointsMatch(p1, p2, desc, tSq)
        return (posDistSq(p1, desc.startPos) < tSq and posDistSq(p2, desc.endPos) < tSq)
            or (posDistSq(p1, desc.endPos) < tSq and posDistSq(p2, desc.startPos) < tSq)
    end

    local tolSq = 0.6 * 0.6
    local matchedGroupIdx = nil
    for gIdx = #self.pieceGroups, 1, -1 do
        local rec = self.pieceGroups[gIdx]
        local segs = rec.segments or rec
        for _, segDesc in ipairs(segs) do
            if endpointsMatch(selStart, selEnd, segDesc, tolSq) then
                matchedGroupIdx = gIdx
                break
            end
        end
        if matchedGroupIdx ~= nil then
            break
        end
    end

    if matchedGroupIdx == nil then
        return
    end

    local rec = self.pieceGroups[matchedGroupIdx]
    local grp = rec.segments or rec

    -- Remember this deleted PlanCoFVD piece's exact parameters so the preview immediately
    -- restores to match the piece that was just deleted!
    if rec.segments ~= nil then
        self.pendingRestorePiece = rec
    end

    -- For single-segment PlanCoFVD pieces, nothing to expand; just remove record and restore preview
    if #grp <= 1 then
        global.table.remove(self.pieceGroups, matchedGroupIdx)
        return
    end

    local okWhole, wholeSel = pcall(api.track.CreateSelectionOfWholeTrack_CommittedOnly, selectionObj.track)
    if not okWhole or wholeSel == nil then
        return
    end

    local okCount, count = pcall(function() return wholeSel:GetLength() end)
    if not okCount or count == nil or count < 1 then
        return
    end

    -- Collect matched singleSelections indexed by their exact contiguous position in grp
    -- so api.track.CombineSelection only ever merges strictly adjacent segments!
    local orderedSels = {}
    local matchedCount = 0
    for i = 1, count do
        local okS, sec = pcall(function() return wholeSel:GetSection(i) end)
        if okS and sec ~= nil then
            local sPos, ePos, singleSel = SpeedSim.GetSectionEndpoints(sec)
            if sPos ~= nil and ePos ~= nil and singleSel ~= nil then
                for gSegIdx, segDesc in ipairs(grp) do
                    if orderedSels[gSegIdx] == nil and endpointsMatch(sPos, ePos, segDesc, tolSq) then
                        orderedSels[gSegIdx] = singleSel
                        matchedCount = matchedCount + 1
                        break
                    end
                end
            end
        end
    end

    if matchedCount > 1 then
        local combined = nil
        for gSegIdx = 1, #grp do
            local segSel = orderedSels[gSegIdx]
            if segSel ~= nil then
                if combined == nil then
                    combined = segSel
                else
                    local okC, nextComb = pcall(api.track.CombineSelection, combined, segSel)
                    if okC and nextComb ~= nil then
                        combined = nextComb
                    else
                        return
                    end
                end
            end
        end
        if combined ~= nil then
            selectionObj.selection = combined
            global.table.remove(self.pieceGroups, matchedGroupIdx)
            setDS("statusText", string.format("Deleted %d-seg PlanCoFVD piece", matchedCount))
        end
    end
end

function PlanCoFVDManager:OnEnterTrackEdit(trackEditMode)
    logger:Info("Entering Track Edit Mode")
    self.trackEditMode = trackEditMode
    self.editingTrackEnd = false
    self.cachedPlan = nil
    self.lastSpeedCache = nil
    self.nodeBaseline = nil
    self.currentTrackHolder = nil
    self.isWaterSlide = false
    self.elementSuspended = false
    self.lastCheckedElemName = nil
    self.lastElemAllowed = true

    -- Always start PlanCoFVD OFF when entering Track Edit Mode (e.g. creating a new coaster)
    self.enabled = false
    if self.displayLine then
        self.displayLine:ClearPoints()
    end

    local trackKey = "default"
    local ok, err = pcall(function()
        local trackEntity = trackEditMode.tActiveData:GetTrackEntity()
        trackKey = tostring(trackEntity)
        self.trackEntityTransform = api.transform.GetTransform(trackEntity)
        local trackHolder = api.track.GetTrackHolder(trackEntity)
        self.currentTrackHolder = trackHolder

        local ev = trackEditMode.tEditValues
        if ev ~= nil then
            self.isWaterSlide = (ev.bIsWaterSlide == true) or (ev.bIsFlume == true)
        end

        local rideType = api.track.GetRideType(trackHolder)
        local trainType = api.track.GetTrainType(trackHolder)
        self.frictionValues = Friction.GetForTrackHolder(trackHolder)
        self.trainLength = Friction.GetTrainLength(trackHolder)
        self.defaultHeartline = Heartlines.GetDefault(rideType, trainType)
        if self.heartlineAuto then
            self.heartline = self.defaultHeartline
        end
        logger:Info(
            "Detected rideType=" .. tostring(rideType)
            .. " trainType=" .. tostring(trainType)
            .. " defaultHeartline=" .. tostring(self.defaultHeartline)
            .. " isWaterSlide=" .. tostring(self.isWaterSlide)
        )
    end)
    if not ok then
        logger:Warn("Could not read ride metadata: " .. tostring(err))
    end

    -- Restore (or create) per-coaster committed node & piece group history so exiting
    -- and re-entering the Track Editor preserves exact G-force continuity & Group Delete!
    self.currentTrackKey = trackKey
    if self.committedNodesByTrack[trackKey] == nil then
        self.committedNodesByTrack[trackKey] = {}
    end
    if self.pieceGroupsByTrack[trackKey] == nil then
        self.pieceGroupsByTrack[trackKey] = {}
    end
    self.committedNodes = self.committedNodesByTrack[trackKey]
    self.pieceGroups = self.pieceGroupsByTrack[trackKey]
    if self.telemetry then
        self.telemetry:Reset()
    end

    self:SyncSettingsToUI()
    setDS("uiMode", "editor")
    if self.overlayUI then
        if self.isWaterSlide then
            self.overlayUI:Hide()
        else
            self.overlayUI:Show()
        end
    end
end

function PlanCoFVDManager:OnExitTrackEdit()
    logger:Info("Exiting Track Edit Mode")
    self.trackEditMode = nil
    self.trackEntityTransform = nil
    self.editingTrackEnd = false
    self.cachedPlan = nil
    if self.displayLine then
        self.displayLine:ClearPoints()
    end
    if self.overlayUI and not self.inRideCam then
        self.overlayUI:Hide()
    end
end

function PlanCoFVDManager:OnEnterRideCam(camHelper)
    logger:Info("Entering Ride Camera (On-Ride POV)")
    self.inRideCam = true
    self.rideCamHelper = camHelper
    self.rideCamEntityID = camHelper and camHelper.rideEntityID or nil

    -- Auto-detect coaster heartline when entering Ride Camera directly from park view
    if self.rideCamEntityID ~= nil then
        pcall(function()
            local trackHolder = api.track.GetTrackHolder(self.rideCamEntityID)
            if trackHolder ~= nil then
                local rideType = api.track.GetRideType(trackHolder)
                local trainType = api.track.GetTrainType(trackHolder)
                self.defaultHeartline = Heartlines.GetDefault(rideType, trainType)
                if self.heartlineAuto then
                    self.heartline = self.defaultHeartline
                end
            end
        end)
    end

    if self.telemetry then
        self.telemetry:Reset()
    end
    self:SyncSettingsToUI()
    setDS("uiMode", "ridecam")
    if self.overlayUI then
        self.overlayUI:Show()
    end
end

function PlanCoFVDManager:GetOrCreateRideTelemetry(rideEntityID)
    local key = tostring(rideEntityID)
    local entry = self.rideTelemetryByID[key]
    if entry == nil then
        local hl = Heartlines.DEFAULT
        pcall(function()
            local th = api.track.GetTrackHolder(rideEntityID)
            if th ~= nil then
                hl = Heartlines.GetDefault(api.track.GetRideType(th), api.track.GetTrainType(th))
            end
        end)
        entry = {
            rideID = rideEntityID,
            telemetry = Telemetry.new(),
            heartline = hl,
            wasMoving = false,
            stoppedTime = 0.0,
        }
        self.rideTelemetryByID[key] = entry
    end
    -- If this is the coaster currently open in PlanCoFVD, honor the user's active Heartline slider / car mode
    if self.currentTrackKey == key then
        entry.heartline = self.heartline
        if self.telemetry ~= nil then
            entry.telemetry:SetCarMode(self.telemetry.carMode)
        end
    end
    return entry
end

function PlanCoFVDManager:InjectHeartlineIntoNativeTestUI(rideEntityID, tRideData, stationEntityID)
    -- Skip flat rides / non-tracked rides
    if tRideData.bIsFlatRide then
        return
    end
    local entry = self:GetOrCreateRideTelemetry(rideEntityID)
    self.activeTestRideID = rideEntityID
    self.activeTestRideTTL = 0.5
    self.activeTestRideHeartline = entry.heartline

    local tel = entry.telemetry
    if tel == nil or (not tel.active and tel.sampleCount < 3) then
        return
    end

    local function writeSubContext(parentCtx, subName, tValues)
        if parentCtx == nil or tValues == nil then
            return
        end
        -- Check Lua path table FIRST (never pass a Lua table to api.ui2.GetDataStoreContext!)
        if type(parentCtx) == "table" then
            local okDH, DatastoreHelper = pcall(require, "Components.UI.DataStore.DatastoreHelper")
            if okDH and DatastoreHelper and DatastoreHelper.SetDataStoreTable then
                local path = {}
                for i = 1, #parentCtx do
                    path[i] = parentCtx[i]
                end
                path[#path + 1] = subName
                pcall(DatastoreHelper.SetDataStoreTable, tValues, path)
            end
            return
        end
        -- Fallback for C++ DataStore context userdata
        local okDH, DatastoreHelper = pcall(require, "Components.UI.DataStore.DatastoreHelper")
        if okDH and DatastoreHelper and DatastoreHelper.SetDataStoreRecursive then
            pcall(DatastoreHelper.SetDataStoreRecursive, { [subName] = tValues }, parentCtx)
        end
    end

    local function writeToContext(ctx)
        if ctx == nil then
            return
        end
        if tel.active then
            writeSubContext(ctx, "liveData", {
                verticalG = tel.vertG,
                lateralG = tel.latG,
            })
        end
        if tel.sampleCount >= 5 then
            writeSubContext(ctx, "testResults", {
                maxVerticalG = tel.maxVertG,
                minVerticalG = tel.minVertG,
                maxLateralG = tel.maxLatG,
            })
        end
    end

    writeToContext(tRideData.oEntityContext)
    if stationEntityID ~= nil and type(tRideData.tStations) == "table" then
        local stData = tRideData.tStations[stationEntityID]
        if type(stData) == "table" and stData.oStationContext ~= nil then
            writeToContext(stData.oStationContext)
        end
    end
end

function PlanCoFVDManager:OnExitRideCam()
    if not self.inRideCam then
        return
    end
    logger:Info("Exiting Ride Camera")
    self.inRideCam = false
    self.rideCamHelper = nil
    self.rideCamEntityID = nil
    if self.telemetry then
        self.telemetry:Reset()
    end
    setDS("liveActive", false)
    if self.trackEditMode ~= nil then
        setDS("uiMode", "editor")
        if self.overlayUI then
            self.overlayUI:Show()
        end
    else
        if self.overlayUI then
            self.overlayUI:Hide()
        end
    end
end

function PlanCoFVDManager:SetTrackBuilderDirty()
    if self.trackEditMode ~= nil and self.trackEditMode.tActiveData ~= nil then
        self.trackEditMode.tActiveData.bEditValuesDirty = true
        if self.trackEditMode.trackHandles ~= nil then
            self.trackEditMode.trackHandles:SetTrackWidgetsFromEditValues()
        end
    end
end

function PlanCoFVDManager:ComputeEndPoint(startT, tData)
    local startPos, startF, startR, startU = extractFrameFromJoinPoint(startT)

    -- Check if we are continuing from a previously committed FVD section
    local matchedNode = self:FindCommittedNodeState(startPos)
    local continuing = (matchedNode ~= nil)

    -- Determine entry speed & real per-train PC2 friction values
    local trackHolder = nil
    if self.trackEditMode and self.trackEditMode.tActiveData then
        local okTH, th = pcall(function()
            local te = self.trackEditMode.tActiveData:GetTrackEntity()
            return api.track.GetTrackHolder(te)
        end)
        if okTH and th ~= nil then
            trackHolder = th
        end
    end

    if (self.frictionValues == nil or self.trainLength == nil or self.trainLength < 0.5) and trackHolder ~= nil then
        if self.frictionValues == nil then
            self.frictionValues = Friction.GetForTrackHolder(trackHolder)
        end
        if self.trainLength == nil or self.trainLength < 0.5 then
            self.trainLength = Friction.GetTrainLength(trackHolder)
        end
    end
    local frictionValues = self.frictionValues or Friction.Default(1.0)

    local startSpeed = self.entrySpeed
    local startVPm = self.entrySpeed
    local speedSummary = "manual"
    local cachedCurvGn = nil
    local activeLiftTail = nil
    if self.autoSpeed then
        if continuing and matchedNode.speed ~= nil then
            startSpeed = matchedNode.speed
            startVPm = matchedNode.pointMassSpeed or matchedNode.speed
            activeLiftTail = matchedNode.liftTail
            speedSummary = "chain"
        else
            local cacheHit = self.lastSpeedCache ~= nil
                and posDistSq(startPos, self.lastSpeedCache.pos) < 0.04
            if cacheHit then
                startSpeed = self.lastSpeedCache.speed
                startVPm = self.lastSpeedCache.speed
                speedSummary = self.lastSpeedCache.summary or "sim"
                cachedCurvGn = self.lastSpeedCache.curvGn
                activeLiftTail = self.lastSpeedCache.liftTail
            else
                -- Refresh friction & train length on cache miss too in case user changed train/car count
                if trackHolder ~= nil then
                    self.frictionValues = Friction.GetForTrackHolder(trackHolder)
                    self.trainLength = Friction.GetTrainLength(trackHolder)
                    frictionValues = self.frictionValues
                end
                local estSpeed, _, summary, curvGn, liftTail = SpeedSim.EstimateSpeedAtPoint(
                    trackHolder,
                    startPos,
                    startU,
                    frictionValues,
                    self.trainLength
                )
                if estSpeed ~= nil then
                    startSpeed = estSpeed
                    startVPm = estSpeed
                    self.entrySpeed = estSpeed
                    speedSummary = summary or "sim"
                    cachedCurvGn = curvGn
                    activeLiftTail = liftTail
                    self.lastSpeedCache = {
                        pos = startPos,
                        speed = estSpeed,
                        summary = speedSummary,
                        curvGn = curvGn,
                        liftTail = liftTail,
                    }
                else
                    speedSummary = summary or "fallback"
                    -- Cache miss result too so we don't rescan the whole track at 60Hz while dragging
                    self.lastSpeedCache = {
                        pos = startPos,
                        speed = self.entrySpeed,
                        summary = speedSummary,
                        curvGn = nil,
                        liftTail = nil,
                    }
                end
            end
        end
    elseif continuing and matchedNode.speed ~= nil then
        startSpeed = matchedNode.speed
        startVPm = matchedNode.pointMassSpeed or matchedNode.speed
        activeLiftTail = matchedNode.liftTail
        speedSummary = "chain"
    end

    -- When continuing from a remembered PlanCoFVD node, use its exact ending G-force & roll rate.
    -- Otherwise use the cached geometric curvature G from the single SpeedSim pass (never rescanning during drag).
    local startGn
    if continuing then
        startGn = matchedNode.gN
    elseif cachedCurvGn ~= nil then
        startGn = cachedCurvGn
    else
        startGn = startU.y
    end
    local startGl = continuing and matchedNode.gL or 0.0
    local startRollRate = continuing and matchedNode.rollRate or 0.0

    local startSlope = 0.0
    local okSlope, s = pcall(function() return startT:GetSlope() end)
    if okSlope and s ~= nil then
        startSlope = s
    end

    local startBank = 0.0
    local okBank, b = pcall(function() return startT:GetBank() end)
    if okBank and b ~= nil then
        startBank = b
    end

    local startWorldPitch = Vec3.worldPitch(startF) or 0.0
    local startWorldYaw = Vec3.worldYaw(startF) or 0.0

    -- Capture initial handle baseline whenever we move to a new build-head node
    -- and guarantee wide unclamped ranges on that node. If PC2 initialized Slope/Curve
    -- off-center (e.g. +31 deg from a steep previous piece), schedule a re-center to 0 deg
    -- so the Pitch/Yaw handles always have symmetric +/-9g / +/-4.5g travel!
    local isRestoredNode = self.restoredPiecePos ~= nil
        and posDistSq(startPos, self.restoredPiecePos) < 0.25
    if self.nodeBaseline == nil or posDistSq(startPos, self.nodeBaseline.pos) > 0.25 then
        applyWideClampRanges(self.trackEditMode)
        if isRestoredNode then
            -- Preserve centered (0, 0) baseline for the restored deleted piece so its restored handles aren't zeroed out!
            self.nodeBaseline = {
                pos = startPos,
                slope = 0.0,
                curve = 0.0,
                bank = startBank,
                worldPitch = startWorldPitch,
                worldYaw = startWorldYaw,
            }
        else
            self.restoredPiecePos = nil
            local initSlope = tData.nSlope or startSlope
            local initCurve = tData.nCurve or 0.0
            self.nodeBaseline = {
                pos = startPos,
                slope = initSlope,
                curve = initCurve,
                bank = tData.nBank or startBank,
                worldPitch = startWorldPitch,
                worldYaw = startWorldYaw,
            }
            if self.pendingRestorePiece == nil and (math.abs(initSlope) > 0.05 or math.abs(initCurve) > 0.05) then
                self.pendingRecenterAxes = true
            end
        end
    else
        self.nodeBaseline.worldPitch = startWorldPitch
        self.nodeBaseline.worldYaw = startWorldYaw
    end

    local effectiveData = tData
    if self.pendingRestoreLength then
        effectiveData = {
            nSlope = tData.nSlope,
            nCurve = tData.nCurve,
            nBank = tData.nBank,
            nLength = 10.0,
        }
    end

    local mapped = Gizmos.MapHandleData(effectiveData, self.nodeBaseline, self.rollMode, {
        gN = startGn,
        gL = startGl,
        rollRate = startRollRate,
    }, self.pitchMode, self.yawMode)

    local result = Solver.Integrate({
        startPos = startPos,
        startF = startF,
        startR = startR,
        startSpeed = startSpeed,
        startPointMassSpeed = startVPm,
        trainLength = self.trainLength or 0.0,
        liftTail = activeLiftTail,
        startGn = startGn,
        endGn = mapped.endGn,
        startGl = startGl,
        endGl = mapped.endGl,
        pitchMode = self.pitchMode,
        targetPitch = mapped.targetPitch,
        yawMode = self.yawMode,
        targetYaw = mapped.targetYaw,
        duration = mapped.duration,
        rollMode = self.rollMode,
        rollValue = mapped.rollValue,
        baseBank = self.nodeBaseline and self.nodeBaseline.bank or startBank,
        startRollRate = startRollRate,
        heartline = self.heartline,
        friction = frictionValues,
        dt = 0.01,
    })

    local resampled = Sampler.Resample(result.samples, {
        targetLength = self.segmentLength,
        maxAngleRad = math.rad(20.0),
        maxRollRad = math.rad(25.0),
    })

    -- Filter resampled points to guarantee minimum spacing (>= 0.5m) and finite coordinates
    -- so C++ CreateSelection never receives coincident or NaN join points.
    local cleanResampled = { resampled[1] }
    for i = 2, #resampled - 1 do
        if posDistSq(resampled[i].spinePos, cleanResampled[#cleanResampled].spinePos) >= 0.25 then
            cleanResampled[#cleanResampled + 1] = resampled[i]
        end
    end
    if #resampled >= 2 then
        local lastPt = resampled[#resampled]
        if posDistSq(lastPt.spinePos, cleanResampled[#cleanResampled].spinePos) < 0.25 and #cleanResampled > 1 then
            cleanResampled[#cleanResampled] = lastPt
        else
            cleanResampled[#cleanResampled + 1] = lastPt
        end
    end
    resampled = cleanResampled

    local joinPoints = {}
    for i = 1, #resampled do
        local jp = sampleToJoinPoint(resampled[i])
        if jp == nil then
            return nil
        end
        joinPoints[i] = jp
    end

    -- Draw smooth 3D preview line along the heartline in world space
    if self.displayLine and self.trackEntityTransform then
        pcall(function()
            local linePts = {}
            local step = math.max(1, math.floor(#result.samples / 80))
            for i = 1, #result.samples, step do
                local hp = result.samples[i].heartPos
                if isFinite(hp.x) and isFinite(hp.y) and isFinite(hp.z) then
                    linePts[#linePts + 1] = self.trackEntityTransform:ToWorldPos(Vector3:new(hp.x, hp.y, hp.z))
                end
            end
            local lastHp = result.samples[#result.samples].heartPos
            if isFinite(lastHp.x) and isFinite(lastHp.y) and isFinite(lastHp.z) then
                linePts[#linePts + 1] = self.trackEntityTransform:ToWorldPos(Vector3:new(lastHp.x, lastHp.y, lastHp.z))
            end
            self.displayLine:SetPoints(linePts)
            self.displayLine:DrawPoints()
        end)
    end

    local segmentDescs = {}
    for i = 2, #resampled do
        segmentDescs[#segmentDescs + 1] = {
            startPos = resampled[i - 1].spinePos,
            endPos = resampled[i].spinePos,
        }
    end

    local nextLiftTail = nil
    if activeLiftTail ~= nil then
        local nextDist = (activeLiftTail.distSinceLift or 0.0) + (result.endState.totalLength or 0.0)
        if nextDist < (self.trainLength or 0.0) * 1.25 then
            nextLiftTail = {
                distSinceLift = nextDist,
                liftFy = activeLiftTail.liftFy,
                liftSpeed = activeLiftTail.liftSpeed,
            }
        end
    end

    local displayRollRad = mapped.rollValue
    if self.rollMode == Solver.ROLL_QUARTIC_WORLD then
        if result.endState.worldRoll ~= nil then
            displayRollRad = result.endState.worldRoll
        elseif result.endState.targetWorldRoll ~= nil then
            displayRollRad = result.endState.targetWorldRoll
        end
    end

    local displayPitchDeg = math.deg(result.endState.worldPitch or startWorldPitch)
    if math.abs(displayPitchDeg) < 0.05 then displayPitchDeg = 0.0 end
    local displayYawDeg = math.deg(result.endState.worldYaw or startWorldYaw)
    if math.abs(displayYawDeg) < 0.05 then displayYawDeg = 0.0 end

    self.cachedPlan = {
        startPos = startPos,
        joinPoints = joinPoints,
        segmentDescs = segmentDescs,
        endState = result.endState,
        mapped = mapped,
        displayRollRad = displayRollRad,
        pitchMode = self.pitchMode,
        yawMode = self.yawMode,
        rollMode = self.rollMode,
        startGn = startGn,
        startGl = startGl,
        startRollRate = startRollRate,
        startWorldPitch = startWorldPitch,
        startWorldYaw = startWorldYaw,
        nextLiftTail = nextLiftTail,
    }

    -- Push live telemetry to UI (avoid "-0.0°" display; show actual solved G-forces in Section Forces!)
    local displayRollDeg = math.deg(displayRollRad)
    if math.abs(displayRollDeg) < 0.05 then
        displayRollDeg = 0.0
    end
    setDS("startGn", startGn)
    setDS("endGn", result.endState.gN)
    setDS("startGl", startGl)
    setDS("endGl", result.endState.gL)
    setDS("pitchDisplay", displayPitchDeg)
    setDS("yawDisplay", displayYawDeg)
    setDS("rollDisplay", displayRollDeg)
    setDS("duration", mapped.duration)
    setDS("sectionLength", result.endState.totalLength)
    setDS("entrySpeed", startSpeed)
    setDS("exitSpeed", result.endState.speed)
    setDS("segmentCount", #joinPoints - 1)
    setDS("stalled", result.stalled)
    setDS(
        "statusText",
        string.format(
            "%s %.1fg→%.1fg | %d pcs | %s | μ=%.3f L=%.1fm",
            continuing and "CONT" or "INIT",
            startGn,
            mapped.endGn,
            #joinPoints - 1,
            speedSummary,
            frictionValues.dynamicFriction or 0,
            self.trainLength or 0.0
        )
    )

    return joinPoints[#joinPoints]
end

function PlanCoFVDManager:CreateMultiSegmentSelections(selectionObj, startT, elementName, editValues, plan)
    local trackHolder = selectionObj.track
    if trackHolder == nil then
        return nil
    end

    local tTrackParams = editValues:GetTrackParams(elementName)
    local tFlexiColours = editValues.tFlexiColours or selectionObj.tFlexiColours
    local jps = plan.joinPoints

    local tSelections = {}
    local prevJP = startT
    for i = 2, #jps do
        local nextJP = jps[i]
        local seg = api.track.CreateSelection(
            trackHolder,
            prevJP,
            nextJP,
            elementName,
            tTrackParams,
            tFlexiColours,
            false
        )
        if seg == nil then
            setDS("statusText", "CreateSelection nil @ seg " .. tostring(i - 1))
            return nil
        end
        tSelections[#tSelections + 1] = seg
        prevJP = nextJP
    end

    return tSelections
end

function PlanCoFVDManager:OnSectionCommitted(plan)
    local es = plan.endState
    local nodeEntry = {
        pos = es.spinePos,
        gN = es.gN,
        gL = es.gL,
        rollRate = es.rollRate,
        speed = es.speed,
        pointMassSpeed = es.pointMassSpeed or es.speed,
        liftTail = plan.nextLiftTail,
    }
    self.committedNodes[#self.committedNodes + 1] = nodeEntry
    if #self.committedNodes > 32 then
        global.table.remove(self.committedNodes, 1)
    end

    -- Record segment endpoints + exact PlanCoFVD params so Delete removes all segments
    -- and restores the preview to match the exact piece that was deleted!
    if plan.segmentDescs ~= nil and #plan.segmentDescs >= 1 and plan.mapped ~= nil then
        self.pieceGroups[#self.pieceGroups + 1] = {
            segments = plan.segmentDescs,
            duration = plan.mapped.duration,
            endGn = es.gN,
            endGl = es.gL,
            targetPitch = plan.mapped.targetPitch,
            targetYaw = plan.mapped.targetYaw,
            pitchMode = plan.pitchMode or self.pitchMode,
            yawMode = plan.yawMode or self.yawMode,
            rollMode = plan.rollMode or self.rollMode,
            rollValue = plan.mapped.rollValue,
            startGn = plan.startGn or 1.0,
            startGl = plan.startGl or 0.0,
            startRollRate = plan.startRollRate or 0.0,
            startWorldPitch = plan.startWorldPitch or 0.0,
            startWorldYaw = plan.startWorldYaw or 0.0,
            startPos = plan.startPos,
        }
        if #self.pieceGroups > 128 then
            global.table.remove(self.pieceGroups, 1)
        end
    end

    self.lastSpeedCache = { pos = es.spinePos, speed = es.speed }
    self.nodeBaseline = nil
    self.restoredPiecePos = nil
    self.restorePieceData = nil
    self.restorePieceTimer = 0.0
    self.pendingRecenterAxes = true

    self.headState = {
        gN = es.gN,
        gL = es.gL,
        rollRate = es.rollRate,
        speed = es.speed,
        lastEndPos = es.spinePos,
    }
    self.entrySpeed = es.speed
    self.cachedPlan = nil

    if self.displayLine then
        self.displayLine:ClearPoints()
    end

    setDS("startGn", es.gN)
    setDS("startGl", es.gL)
    setDS("entrySpeed", es.speed)
end

function PlanCoFVDManager:Advance(deltaTime)
    if self.pendingResetPeaks then
        self.pendingResetPeaks = false
        if self.telemetry then
            self.telemetry:ResetPeaks()
        end
        if self.activeTestRideID ~= nil then
            local entry = self.rideTelemetryByID[tostring(self.activeTestRideID)]
            if entry and entry.telemetry then
                entry.telemetry:ResetPeaks()
            end
        end
    end

    local dtSim = deltaTime
    if dtSim == nil or dtSim <= 0 then
        local okDt, dtApi = pcall(function() return api.time.GetDeltaTime() end)
        if okDt and type(dtApi) == "number" then
            dtSim = dtApi
        else
            dtSim = 0.016
        end
    end

    -- Step native Test UI per-ride heartline telemetry ONLY while UpdateTestingStats is actively ticking
    -- (TTL auto-clears activeTestRideID so we never poll a deleted/freed ride entity ID!)
    if self.activeTestRideID ~= nil then
        self.activeTestRideTTL = self.activeTestRideTTL - dtSim
        if self.activeTestRideTTL <= 0.0 then
            self.activeTestRideID = nil
            self.activeTestRideTTL = 0.0
        else
            local entry = self.rideTelemetryByID[tostring(self.activeTestRideID)]
            if entry ~= nil and entry.telemetry ~= nil then
                local hl = entry.heartline
                if self.currentTrackKey == tostring(self.activeTestRideID) then
                    hl = self.heartline
                end
                local okLive = entry.telemetry:PollPC2Train(self.activeTestRideID, hl, dtSim)
                if okLive then
                    if entry.telemetry.measuredTrainLength ~= nil and entry.telemetry.measuredTrainLength >= 0.5
                        and self.currentTrackKey == tostring(self.activeTestRideID)
                    then
                        self.trainLength = entry.telemetry.measuredTrainLength
                    end
                    local moving = math.abs(entry.telemetry.speed) > 1.5
                    if moving and not entry.wasMoving and entry.stoppedTime > 1.5 then
                        entry.telemetry:ResetPeaks()
                    end
                    if moving then
                        entry.wasMoving = true
                        entry.stoppedTime = 0.0
                    else
                        entry.wasMoving = false
                        entry.stoppedTime = entry.stoppedTime + dtSim
                    end
                else
                    entry.wasMoving = false
                    entry.stoppedTime = entry.stoppedTime + dtSim
                end
            end
        end
    end

    if self.trackEditMode == nil or self.trackEditMode.tActiveData == nil then
        return
    end

    if self.restorePieceTimer > 0.0 then
        self.restorePieceTimer = self.restorePieceTimer - (deltaTime or 0.016)
        if self.restorePieceTimer <= 0.0 then
            self.restorePieceTimer = 0.0
            self.restorePieceData = nil
        end
    end

    if self.pendingResetHead then
        self.pendingResetHead = false
        self:ResetBuildHead()
    end

    -- Track whether the currently selected track element type suspends PlanCoFVD (e.g. Lift, Launch, Brake, Station)
    local nowSuspended = not isElementAllowedForPlanCoFVD(self)
    if nowSuspended ~= self.elementSuspended then
        self.elementSuspended = nowSuspended
        setDS("elementSuspended", nowSuspended)
        setDS("handlesActive", self.enabled and not nowSuspended and not self.isWaterSlide)
        if nowSuspended then
            self.cachedPlan = nil
            self.nodeBaseline = nil
            if self.displayLine then
                self.displayLine:ClearPoints()
            end
            setDS("statusText", "Paused on special/non-standard track")
            self.pendingRefreshRanges = true
        else
            self.lastSpeedCache = nil
            self.nodeBaseline = nil
            if self.enabled then
                self.pendingRefreshRanges = true
                self.pendingRestoreLength = true
            end
        end
    end

    local newEndEdit = self.trackEditMode.tActiveData:IsAddingAfterSelection()
    if newEndEdit ~= self.editingTrackEnd then
        self.editingTrackEnd = newEndEdit
        -- Always re-evaluate track speed when re-entering track-end building (e.g. after editing a launch)
        self.lastSpeedCache = nil
        if self.restoredPiecePos == nil and self.pendingRestorePiece == nil then
            self.nodeBaseline = nil
        end
        if not self.editingTrackEnd then
            self.cachedPlan = nil
            if self.displayLine then
                self.displayLine:ClearPoints()
            end
        end
    end

    if self.pendingRefreshRanges then
        self.pendingRefreshRanges = false
        if self.trackEditMode.tEditValues ~= nil then
            pcall(function()
                local ev = self.trackEditMode.tEditValues
                if ev.sElementName ~= nil then
                    ev:SetTrackParamsRangesForElement(ev.sElementName)
                end
                if self.trackEditMode.SetTrackParamClampRanges then
                    self.trackEditMode:SetTrackParamClampRanges()
                end
                if self.enabled and not self.elementSuspended then
                    applyWideClampRanges(self.trackEditMode)
                end
            end)
        end
        self.pendingDirty = true
    end

    if self.pendingRestoreLength then
        self.pendingRestoreLength = false
        if self.enabled and not self.elementSuspended and self.trackEditMode.tEditValues ~= nil then
            pcall(function()
                local ev = self.trackEditMode.tEditValues
                if ev.sElementName ~= nil then
                    ev:SetTrackParamsRangesForElement(ev.sElementName)
                end
                applyWideClampRanges(self.trackEditMode)
                ev:SetTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                ev:UpdateLiveTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                ev:SetTrackParam(api.track.TrackParam_CurveRange, 0.0)
                ev:UpdateLiveTrackParam(api.track.TrackParam_CurveRange, 0.0)
                ev:SetTrackParam(api.track.TrackParam_LengthRange, 10.0)
                ev:UpdateLiveTrackParam(api.track.TrackParam_LengthRange, 10.0)
            end)
            self.nodeBaseline = nil
        end
        self.pendingDirty = true
    end

    -- Apply pendingRestorePiece here too as a safety net once PC2 is back in adding state after Delete
    if self.pendingRestorePiece ~= nil and self.enabled and self.editingTrackEnd and self.trackEditMode.tEditValues ~= nil then
        local piece = self.pendingRestorePiece
        self.pendingRestorePiece = nil
        self.pendingRestoreLength = false
        self.pendingRecenterAxes = false
        self.restorePieceData = piece
        self.restorePieceTimer = 0.35
        local ev = self.trackEditMode.tEditValues
        if piece.rollMode ~= nil then
            self.rollMode = piece.rollMode
            setDS("rollMode", self.rollMode)
        end
        if piece.pitchMode ~= nil then
            self.pitchMode = piece.pitchMode
            setDS("pitchMode", self.pitchMode)
        end
        if piece.yawMode ~= nil then
            self.yawMode = piece.yawMode
            setDS("yawMode", self.yawMode)
        end
        local baseBank = 0.0
        pcall(function()
            if ev.Bank and ev.Bank.GetValue then baseBank = ev.Bank:GetValue() end
        end)
        local baseline = {
            pos = piece.startPos,
            slope = 0.0,
            curve = 0.0,
            bank = baseBank,
            worldPitch = piece.startWorldPitch or 0.0,
            worldYaw = piece.startWorldYaw or 0.0,
        }
        self.nodeBaseline = baseline
        self.restoredPiecePos = piece.startPos
        local handles = Gizmos.UnmapToHandleData(
            {
                endGn = piece.endGn,
                endGl = piece.endGl,
                targetPitch = piece.targetPitch,
                targetYaw = piece.targetYaw,
                rollValue = piece.rollValue,
                duration = piece.duration,
            },
            baseline,
            piece.rollMode,
            { gN = piece.startGn, gL = piece.startGl, rollRate = piece.startRollRate },
            piece.pitchMode,
            piece.yawMode
        )
        pcall(function()
            if ev.sElementName ~= nil then ev:SetTrackParamsRangesForElement(ev.sElementName) end
            applyWideClampRanges(self.trackEditMode)
            ev:SetTrackParam(api.track.TrackParam_LengthRange, handles.nLength)
            ev:UpdateLiveTrackParam(api.track.TrackParam_LengthRange, handles.nLength)
            ev:SetTrackParam(api.track.TrackParam_SlopeRange, handles.nSlope)
            ev:UpdateLiveTrackParam(api.track.TrackParam_SlopeRange, handles.nSlope)
            ev:SetTrackParam(api.track.TrackParam_CurveRange, handles.nCurve)
            ev:UpdateLiveTrackParam(api.track.TrackParam_CurveRange, handles.nCurve)
            ev:SetTrackParam(api.track.TrackParam_BankingRange, handles.nBank)
            ev:UpdateLiveTrackParam(api.track.TrackParam_BankingRange, handles.nBank)
        end)
        self.pendingDirty = true
    end

    if self.pendingRecenterAxes then
        self.pendingRecenterAxes = false
        if self.enabled and not self.elementSuspended and self.trackEditMode.tEditValues ~= nil
            and self.pendingRestorePiece == nil and self.restoredPiecePos == nil
        then
            pcall(function()
                local ev = self.trackEditMode.tEditValues
                applyWideClampRanges(self.trackEditMode)
                ev:SetTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                ev:UpdateLiveTrackParam(api.track.TrackParam_SlopeRange, 0.0)
                ev:SetTrackParam(api.track.TrackParam_CurveRange, 0.0)
                ev:UpdateLiveTrackParam(api.track.TrackParam_CurveRange, 0.0)
            end)
            if self.nodeBaseline ~= nil then
                self.nodeBaseline.slope = 0.0
                self.nodeBaseline.curve = 0.0
            end
            self.pendingDirty = true
        end
    end

    if self.pendingDirty then
        self.pendingDirty = false
        self:SetTrackBuilderDirty()
    end
end

Mutators.VerifyManagerModule(PlanCoFVDManager)
