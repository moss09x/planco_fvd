import * as DataStore from "/js/common/core/DataStore.js";
import * as Engine from "/js/common/core/Engine.js";
import * as Input from "/js/common/core/Input.js";
import * as Localisation from "/js/common/core/Localisation.js";
import * as Player from "/js/common/core/Player.js";
import * as System from "/js/common/core/System.js";
import * as preact from "/js/common/lib/preact.js";
import * as Format from "/js/common/util/LocalisationUtil.js";

import { loadCSS } from "/js/common/util/CSSUtil.js";
import { TickButton } from "/js/common/components/Tick.js";
import { Button } from "/js/project/components/Button.js";
import { SliderRow } from "/js/project/components/SliderRow.js";
import { ListStepperRow } from "/js/project/components/ListStepperRow.js";
import { Panel, PanelType } from "/js/project/components/panel/Panel.js";
import { DataStoreHelper } from "/js/common/util/DataStoreHelper.js";

import * as AccentColorUtil from "/js/project/utils/AccentColorUtil.js";
import * as FontConfig from "/js/config/FontConfig.js";
import * as UIScaleUtil from "/js/project/utils/UIScaleUtil.js";
FontConfig;
AccentColorUtil;
UIScaleUtil;

Engine.initialiseSystems([
    { system: Engine.Systems.System, initialiser: System.attachToEngineReadyForSystem },
    { system: Engine.Systems.DataStore, initialiser: DataStore.attachToEngineReadyForSystem },
    { system: Engine.Systems.Input, initialiser: Input.attachToEngineReadyForSystem },
    { system: Engine.Systems.Localisation, initialiser: Localisation.attachToEngineReadyForSystem },
    { system: Engine.Systems.Player, initialiser: Player.attachToEngineReadyForSystem },
]);

Engine.whenReady.then(async () => {
    await loadCSS("project/Shared");
    loadCSS("project/components/UtilityToggleableSliderContainer");
    preact.render(preact.h(PlanCoFVDOverlay, null), document.body);
    Engine.sendEvent("OnReady");
}).catch(Engine.defaultCatch);

const ROLL_MODES = ["quartic_world", "cubic_rate"];
const ROLL_LABELS = [
    Format.stringLiteral("Quartic"),
    Format.stringLiteral("Cubic (deg/s)"),
];

const AXIS_MODES = ["force", "angle"];
const AXIS_LABELS = [
    Format.stringLiteral("Force (g)"),
    Format.stringLiteral("Angle (°)"),
];

function fmt(n, dp = 1) {
    if (typeof n !== "number" || Number.isNaN(n)) return (0).toFixed(dp);
    return n.toFixed(dp);
}

class PlanCoFVDOverlay extends preact.Component {
    static defaultProps = {
        moduleName: "PlanCoFVDUI",
    };

    state = {
        visible: false,
        enabled: false,
        elementSuspended: false,
        pitchMode: "force",
        yawMode: "force",
        rollMode: "quartic_world",
        heartlineAuto: true,
        heartline: 1.1,
        defaultHeartline: 1.1,
        autoSpeed: true,
        entrySpeed: 20.0,
        segmentLength: 4.0,
        startGn: 1.0,
        endGn: 1.0,
        startGl: 0.0,
        endGl: 0.0,
        pitchDisplay: 0.0,
        yawDisplay: 0.0,
        rollDisplay: 0.0,
        duration: 1.0,
        exitSpeed: 20.0,
        stalled: false,
    };

    _helper = undefined;

    componentWillMount() {
        Engine.addListener("Show", this.onShow);
        Engine.addListener("Hide", this.onHide);

        this._helper = new DataStoreHelper();
        const keys = [
            "enabled",
            "elementSuspended",
            "pitchMode",
            "yawMode",
            "rollMode",
            "heartlineAuto",
            "heartline",
            "defaultHeartline",
            "autoSpeed",
            "entrySpeed",
            "segmentLength",
            "startGn",
            "endGn",
            "startGl",
            "endGl",
            "pitchDisplay",
            "yawDisplay",
            "rollDisplay",
            "duration",
            "exitSpeed",
            "stalled",
        ];

        for (const k of keys) {
            this._helper.addPropertyListener(["PlanCoFVD"], k, (value) => {
                this.setState({ [k]: value });
            });
        }

        this._helper.getAllPropertiesNow();
    }

    componentWillUnmount() {
        Engine.removeListener("Show", this.onShow);
        Engine.removeListener("Hide", this.onHide);
        if (this._helper) {
            this._helper.clear();
            this._helper = undefined;
        }
    }

    onShow = () => {
        this.setState({ visible: true });
    };

    onHide = () => {
        this.setState({ visible: false });
    };

    onToggleEnabledButton = () => {
        const next = !this.state.enabled;
        this.setState({ enabled: next });
        Engine.sendEvent("PlanCoFVD_ToggleEnabled", next);
    };

    onRollModeIndexChanged = (idx) => {
        const mode = ROLL_MODES[idx] || "quartic_world";
        this.setState({ rollMode: mode });
        Engine.sendEvent("PlanCoFVD_RollModeChanged", mode);
    };

    onPitchModeIndexChanged = (idx) => {
        const mode = AXIS_MODES[idx] || "force";
        this.setState({ pitchMode: mode });
        Engine.sendEvent("PlanCoFVD_PitchModeChanged", mode);
    };

    onYawModeIndexChanged = (idx) => {
        const mode = AXIS_MODES[idx] || "force";
        this.setState({ yawMode: mode });
        Engine.sendEvent("PlanCoFVD_YawModeChanged", mode);
    };

    onOverrideSpeedToggle = (overrideOn) => {
        const isAuto = !Boolean(overrideOn);
        this.setState({ autoSpeed: isAuto });
        Engine.sendEvent("PlanCoFVD_AutoSpeedChanged", isAuto);
    };

    onEntrySpeedChanged = (val) => {
        this.setState({ entrySpeed: val, autoSpeed: false });
        Engine.sendEvent("PlanCoFVD_EntrySpeedChanged", val);
    };

    onOverrideHeartlineToggle = (overrideOn) => {
        const isAuto = !Boolean(overrideOn);
        this.setState({ heartlineAuto: isAuto });
        Engine.sendEvent("PlanCoFVD_HeartlineAutoChanged", isAuto);
    };

    onHeartlineChanged = (val) => {
        this.setState({ heartline: val, heartlineAuto: false });
        Engine.sendEvent("PlanCoFVD_HeartlineChanged", val);
    };

    onSegmentLengthChanged = (val) => {
        this.setState({ segmentLength: val });
        Engine.sendEvent("PlanCoFVD_SegmentLengthChanged", val);
    };

    onResetHead = () => {
        Engine.sendEvent("PlanCoFVD_ResetHeadRequested");
    };

    formatSegment = (v) => Format.stringLiteral(`${fmt(v, 0)} m`);
    formatSpeed = (v) => (this.state.autoSpeed ? Format.stringLiteral("Auto") : Format.stringLiteral(`${fmt(v, 1)} m/s`));
    formatHeartline = (v) =>
        this.state.heartlineAuto
            ? Format.stringLiteral("Auto")
            : Format.stringLiteral(`${fmt(v, 2)} m`);

    render(props, state) {
        if (!state.visible) {
            return preact.h("div", { className: "PlanCoFVDUI_root" });
        }

        const rollIdx = Math.max(0, ROLL_MODES.indexOf(state.rollMode));
        const pitchIdx = Math.max(0, AXIS_MODES.indexOf(state.pitchMode));
        const yawIdx = Math.max(0, AXIS_MODES.indexOf(state.yawMode));
        const rollText =
            state.rollMode === "cubic_rate"
                ? `${fmt(state.rollDisplay, 1)} °/s`
                : `${fmt(state.rollDisplay, 1)}°`;

        const overrideSpeed = !state.autoSpeed;
        const overrideHeartline = !state.heartlineAuto;

        const children = [
            preact.h(
                "div",
                { className: state.enabled ? "PlanCoFVDUI_card" : "PlanCoFVDUI_card PlanCoFVDUI_cardLast" },
                preact.h(
                    "div",
                    { className: "PlanCoFVDUI_fullBtn" },
                    preact.h(Button, {
                        label: Format.stringLiteral(state.enabled ? "Disable PlanCoFVD" : "Enable PlanCoFVD"),
                        selected: state.enabled,
                        modifiers: "stretch",
                        onSelect: this.onToggleEnabledButton,
                    })
                )
            ),
        ];

        if (state.enabled && state.elementSuspended) {
            children.push(
                preact.h(
                    "div",
                    { className: "PlanCoFVDUI_notice" },
                    "Paused on non-standard track"
                )
            );
        } else if (state.enabled) {
            children.push(
                // Card 1: Section Forces
                preact.h(
                    "div",
                    { className: "PlanCoFVDUI_card" },
                    preact.h("div", { className: "PlanCoFVDUI_cardTitle" }, "Section Forces"),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_metricList" },
                        preact.h(
                            "div",
                            { className: "PlanCoFVDUI_metricRow" },
                            preact.h("span", { className: "PlanCoFVDUI_metricLabel" }, "Vertical G"),
                            preact.h(
                                "span",
                                { className: "PlanCoFVDUI_metricValue" },
                                `${fmt(state.startGn, 2)} → ${fmt(state.endGn, 2)} g`
                            )
                        ),
                        preact.h(
                            "div",
                            { className: "PlanCoFVDUI_metricRow" },
                            preact.h("span", { className: "PlanCoFVDUI_metricLabel" }, "Lateral G"),
                            preact.h(
                                "span",
                                { className: "PlanCoFVDUI_metricValue" },
                                `${fmt(state.startGl, 2)} → ${fmt(state.endGl, 2)} g`
                            )
                        ),
                        preact.h(
                            "div",
                            { className: "PlanCoFVDUI_metricRow" },
                            preact.h("span", { className: "PlanCoFVDUI_metricLabel" }, "Roll / Time"),
                            preact.h(
                                "span",
                                { className: "PlanCoFVDUI_metricValue" },
                                `${rollText} · ${fmt(state.duration, 1)} s`
                            )
                        ),
                        preact.h(
                            "div",
                            { className: "PlanCoFVDUI_metricRow PlanCoFVDUI_metricRowLast" },
                            preact.h("span", { className: "PlanCoFVDUI_metricLabel" }, "Speed"),
                            preact.h(
                                "span",
                                { className: "PlanCoFVDUI_metricValue" },
                                `${fmt(state.entrySpeed, 1)} → ${fmt(state.exitSpeed, 1)} m/s`
                            )
                        )
                    ),
                    state.stalled
                        ? preact.h("div", { className: "PlanCoFVDUI_stallWarn" }, "Train speed stalled")
                        : null
                ),

                // Card 2: Settings (matching PC2's native SliderRow + TickButton rows)
                preact.h(
                    "div",
                    { className: "PlanCoFVDUI_card" },
                    preact.h("div", { className: "PlanCoFVDUI_cardTitle" }, "Settings"),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRow" },
                        preact.h(ListStepperRow, {
                            showInputIcon: true,
                            modal: true,
                            label: Format.stringLiteral("Pitch Mode"),
                            items: AXIS_LABELS,
                            listIndex: pitchIdx,
                            onChange: this.onPitchModeIndexChanged,
                        })
                    ),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRow" },
                        preact.h(ListStepperRow, {
                            showInputIcon: true,
                            modal: true,
                            label: Format.stringLiteral("Yaw Mode"),
                            items: AXIS_LABELS,
                            listIndex: yawIdx,
                            onChange: this.onYawModeIndexChanged,
                        })
                    ),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRow" },
                        preact.h(ListStepperRow, {
                            showInputIcon: true,
                            modal: true,
                            label: Format.stringLiteral("Roll Mode"),
                            items: ROLL_LABELS,
                            listIndex: rollIdx,
                            onChange: this.onRollModeIndexChanged,
                        })
                    ),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRow" },
                        preact.h(SliderRow, {
                            label: Format.stringLiteral("Segment"),
                            min: 2.0,
                            max: 8.0,
                            step: 2.0,
                            formatter: this.formatSegment,
                            value: state.segmentLength,
                            onChange: this.onSegmentLengthChanged,
                            focusable: true,
                        })
                    ),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRow" },
                        preact.h(
                            SliderRow,
                            {
                                label: Format.stringLiteral("Override Speed"),
                                modifiers: "noSpacingChildren hasTickButton",
                                min: 3.0,
                                max: 60.0,
                                step: 0.5,
                                formatter: this.formatSpeed,
                                value: state.entrySpeed,
                                onChange: this.onEntrySpeedChanged,
                                focusable: true,
                            },
                            preact.h(TickButton, {
                                rootClassName: "UtilityToggleableSliderContainer_tick noflex",
                                ticked: overrideSpeed,
                                onToggle: this.onOverrideSpeedToggle,
                            })
                        )
                    ),
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_cardRowLast" },
                        preact.h(
                            SliderRow,
                            {
                                label: Format.stringLiteral("Override Heartline"),
                                modifiers: "noSpacingChildren hasTickButton",
                                min: -2.0,
                                max: 2.0,
                                step: 0.05,
                                formatter: this.formatHeartline,
                                value: state.heartline,
                                onChange: this.onHeartlineChanged,
                                focusable: true,
                            },
                            preact.h(TickButton, {
                                rootClassName: "UtilityToggleableSliderContainer_tick noflex",
                                ticked: overrideHeartline,
                                onToggle: this.onOverrideHeartlineToggle,
                            })
                        )
                    )
                ),

                // Footer action inside matching card
                preact.h(
                    "div",
                    { className: "PlanCoFVDUI_card PlanCoFVDUI_cardLast" },
                    preact.h(
                        "div",
                        { className: "PlanCoFVDUI_fullBtn" },
                        preact.h(Button, {
                            label: Format.stringLiteral("Reset Continuity"),
                            modifiers: "stretch",
                            onSelect: this.onResetHead,
                        })
                    )
                )
            );
        }

        return preact.h(
            "div",
            { className: "PlanCoFVDUI_root" },
            preact.h(Panel, {
                rootClassName: "PlanCoFVDUI_panel",
                type: PanelType.default,
                title: Format.stringLiteral("PlanCoFVD"),
                children: preact.h("div", { className: "PlanCoFVDUI_inner" }, children),
            })
        );
    }
}
