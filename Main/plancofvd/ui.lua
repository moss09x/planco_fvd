local global = _G
local require = global.require
---@diagnostic disable-next-line: deprecated
local module = global.module

local Object = require("Common.object")
local GamefaceUIWrapper = require("UI.GamefaceUIWrapper")
local logger = require("forgeutils.logger").Get("PlanCoFVDUI", "INFO")

---@class PlanCoFVDUI
local PlanCoFVDUI = module(..., Object.subclass(GamefaceUIWrapper))
local ObjectNew = PlanCoFVDUI.new

function PlanCoFVDUI:new(_fnOnReadyCallback)
    logger:Info("Creating PlanCoFVDUI")
    local oNew = ObjectNew(PlanCoFVDUI)
    local tInitSettings = {
        sViewName = "PlanCoFVDUI",
        sViewAddress = "coui://UIGameface/PlanCoFVD_Overlay.html",
        bStartEnabled = true,
        fnOnReadyCallback = _fnOnReadyCallback,
        nViewDepth = 0,
        nViewWidth = 1920,
        nViewHeight = 1080,
        bRegisterWrapper = true,
    }
    oNew:Init(tInitSettings)
    return oNew
end

function PlanCoFVDUI:AddListener_ToggleEnabled(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_ToggleEnabled", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_RollModeChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_RollModeChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_PitchModeChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_PitchModeChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_YawModeChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_YawModeChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_HeartlineChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_HeartlineChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_HeartlineAutoChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_HeartlineAutoChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_EntrySpeedChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_EntrySpeedChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_AutoSpeedChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_AutoSpeedChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_SegmentLengthChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_SegmentLengthChanged", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_ResetHeadRequested(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_ResetHeadRequested", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_ResetPeaksRequested(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_ResetPeaksRequested", 1, _callback, _self)
end

function PlanCoFVDUI:AddListener_TelemetryCarChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("PlanCoFVD_TelemetryCarChanged", 1, _callback, _self)
end

function PlanCoFVDUI:Show()
    ---@diagnostic disable-next-line: undefined-field
    self:TriggerEventAtNextAdvance("Show")
end

function PlanCoFVDUI:Hide()
    ---@diagnostic disable-next-line: undefined-field
    self:TriggerEventAtNextAdvance("Hide")
end
