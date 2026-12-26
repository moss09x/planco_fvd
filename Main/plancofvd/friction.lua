local global = _G
---@diagnostic disable-next-line: undefined-field
local api = global.api
local pcall = global.pcall
local require = global.require
local type = global.type

local Friction = {}

-- Calibrated Planet Coaster 2 defaults (median values from TrackedRideCars.Trains)
Friction.DEFAULT_STATIC = 0.06
Friction.DEFAULT_DYNAMIC = 0.038
Friction.DEFAULT_AIR = 0.00045

function Friction.Default(mult)
    return {
        staticFriction = Friction.DEFAULT_STATIC,
        dynamicFriction = Friction.DEFAULT_DYNAMIC,
        airResistance = Friction.DEFAULT_AIR,
        frictionMultiplier = mult or 1.0,
        fromDB = false,
    }
end

--- Queries Planet Coaster 2's TrackedRideCars.Trains table via ForgeUtils for the exact
--- per-train DynamicFriction, AirResistance (divided by total train mass), and FrictionMultiplier.
---@param trackHolder any
---@return table frictionValues
function Friction.GetForTrackHolder(trackHolder)
    if trackHolder == nil or api == nil or api.track == nil then
        return Friction.Default(1.0)
    end

    local mult = 1.0
    local okM, enabled, mVal = pcall(api.track.GetFrictionMultiplier, trackHolder)
    if okM and enabled and type(mVal) == "number" and mVal > 0 then
        mult = mVal
    end

    local okTrain, trainType = pcall(api.track.GetTrainType, trackHolder)
    local okMass, mass = pcall(api.track.GetMassOfAllCars, trackHolder)
    if not okTrain or trainType == nil then
        return Friction.Default(mult)
    end

    local okDB, TrackedRideCars = pcall(require, "forgeutils.internal.database.TrackedRideCars")
    if not okDB or TrackedRideCars == nil or TrackedRideCars.Trains__Select == nil then
        return Friction.Default(mult)
    end

    local okRow, row = pcall(TrackedRideCars.Trains__Select, trainType)
    if not okRow or type(row) ~= "table" then
        return Friction.Default(mult)
    end

    local dynFric = (type(row.DynamicFriction) == "number") and row.DynamicFriction or Friction.DEFAULT_DYNAMIC
    local statFric = (type(row.StaticFriction) == "number") and row.StaticFriction or Friction.DEFAULT_STATIC
    local airRes = Friction.DEFAULT_AIR
    if type(row.AirResistance) == "number" and okMass and type(mass) == "number" and mass > 1.0 then
        airRes = row.AirResistance / mass
    end

    return {
        staticFriction = statFric,
        dynamicFriction = dynFric,
        airResistance = airRes,
        frictionMultiplier = mult,
        fromDB = true,
    }
end

--- Computes the exact total train length (in meters) for the active trackHolder & car count
--- using a fast binary search on worldAPI.trackedrides:LimitNumberOfCarsByTrainLength,
--- with a reliable car-count fallback so train-length CoM correction never silently disables.
---@param trackHolder any
---@return number trainLengthMeters
function Friction.GetTrainLength(trackHolder)
    if trackHolder == nil or api == nil or api.track == nil then
        return 0.0
    end

    local numCars = 4
    local okNum, nc = pcall(api.track.GetNumCarsPerTrain, trackHolder)
    if okNum and type(nc) == "number" and nc >= 1 then
        numCars = nc
    end
    local okMM, _, maxCars = pcall(api.track.GetMinMaxCarsPerTrain, trackHolder)
    if okMM and type(maxCars) == "number" and maxCars >= 1 and numCars > maxCars then
        numCars = maxCars
    end

    local fallbackLen = numCars * 2.4

    if api.world == nil then
        return fallbackLen
    end

    local ok, len = pcall(function()
        local worldAPI = api.world.GetWorldAPIs()
        if worldAPI == nil or worldAPI.trackedrides == nil then
            return fallbackLen
        end
        local tr = worldAPI.trackedrides
        local sTrainType = api.track.GetTrainType(trackHolder)
        if sTrainType == nil then
            return fallbackLen
        end

        -- Probe the achievable car count at 80m
        local okProbe, maxFit = pcall(function()
            return tr:LimitNumberOfCarsByTrainLength(sTrainType, numCars, 80.0)
        end)
        if not okProbe or type(maxFit) ~= "number" or maxFit < 1 then
            return fallbackLen
        end

        -- Binary search for exact length where LimitNumberOfCarsByTrainLength reaches maxFit
        local lo = 0.0
        local hi = 80.0
        for _ = 1, 16 do
            local mid = 0.5 * (lo + hi)
            local okStep, fit = pcall(function()
                return tr:LimitNumberOfCarsByTrainLength(sTrainType, maxFit, mid)
            end)
            if okStep and type(fit) == "number" and fit >= maxFit then
                hi = mid
            else
                lo = mid
            end
        end

        if hi < 0.5 or hi >= 79.5 then
            return fallbackLen
        end
        return hi
    end)

    if ok and type(len) == "number" and len >= 0.5 and len < 90.0 then
        return len
    end
    return fallbackLen
end

return Friction
