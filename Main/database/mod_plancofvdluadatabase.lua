local global = _G
local table = global.table
local pairs = global.pairs
local require = global.require

---@diagnostic disable-next-line: undefined-field
local api = global.api

local logger = require("forgeutils.logger").Get("Mod_PlanCoFVDLuaDatabase", "INFO")

local LuaDB = {}

function LuaDB.AddContentToCall(_tContentToCall)
    ---@diagnostic disable-next-line: undefined-field
    if not api.acse or api.acse.versionNumber < 0.7 then
        return
    end
    table.insert(_tContentToCall, require("database.mod_plancofvdluadatabase"))
end

function LuaDB.Init()
    require("forgeutils.moddb").RegisterMod("Mod_PlanCoFVD", 1.0)
    logger:Info("Mod_PlanCoFVD Init()")
    api.ui2.MapResources("PlanCoFVDUI")
    require("managers.mod_plancofvd").SetupHooks()
end

function LuaDB.Shutdown()
    logger:Info("Mod_PlanCoFVD Shutdown()")
    api.ui2.UnmapResources("PlanCoFVDUI")
end

LuaDB.tManagers = {
    ["Environments.CPTEnvironment"] = {
        ["managers.mod_plancofvd"] = {},
    },
}

function LuaDB.AddLuaManagers(_fnAdd)
    for sEnvironmentName, tParams in pairs(LuaDB.tManagers) do
        _fnAdd(sEnvironmentName, tParams)
    end
end

return LuaDB
