import { DataStoreHelper } from "/js/common/util/DataStoreHelper.js";
import { CoasterWidget } from "/js/project/modules/coasterWidgets/components/CoasterWidget.js";

const feState = {
    handlesActive: false,
    pitchMode: "force",
    yawMode: "force",
    endGn: 1.0,
    endGl: 0.0,
    pitchDisplay: 0.0,
    yawDisplay: 0.0,
    rollDisplay: 0.0,
    rollMode: "quartic_world",
    duration: 1.0,
};

function fmt(n, dp = 1) {
    if (typeof n !== "number" || Number.isNaN(n)) return "0.0";
    const s = n.toFixed(dp);
    return s === "-0.0" ? "0.0" : s;
}

function formatLabelForWidget(id, icon) {
    const key = ((id || "") + " " + (icon || "")).toLowerCase();
    if (key.includes("vertical")) {
        if (feState.pitchMode === "angle") {
            return `${fmt(feState.pitchDisplay, 1)}°`;
        }
        return `${fmt(feState.endGn, 1)} g`;
    }
    if (key.includes("horizontal")) {
        if (feState.yawMode === "angle") {
            return `${fmt(feState.yawDisplay, 1)}°`;
        }
        return `${fmt(feState.endGl, 1)} g`;
    }
    if (key.includes("length")) {
        return `${fmt(feState.duration, 1)} s`;
    }
    if (key.includes("bank")) {
        if (feState.rollMode === "cubic_rate") {
            return `${fmt(feState.rollDisplay, 1)}°/s`;
        }
        return `${fmt(feState.rollDisplay, 1)}°`;
    }
    return null;
}

// Preact 8 VNode shape: { nodeName, children: [...], attributes: { className, ... } }
function replaceLabelInVNode(vnode, text) {
    if (!vnode || typeof vnode !== "object") return false;
    const attrs = vnode.attributes;
    if (attrs && typeof attrs.className === "string" && attrs.className.includes("CoasterWidget_label")) {
        vnode.children = [text];
        return true;
    }
    if (Array.isArray(vnode.children)) {
        for (const child of vnode.children) {
            if (replaceLabelInVNode(child, text)) {
                return true;
            }
        }
    }
    return false;
}

const activeWidgets = new Set();

const origMount = CoasterWidget.prototype.componentWillMount;
CoasterWidget.prototype.componentWillMount = function () {
    activeWidgets.add(this);
    if (origMount) return origMount.call(this);
};

const origUnmount = CoasterWidget.prototype.componentWillUnmount;
CoasterWidget.prototype.componentWillUnmount = function () {
    activeWidgets.delete(this);
    if (origUnmount) return origUnmount.call(this);
};

const origRender = CoasterWidget.prototype.render;
CoasterWidget.prototype.render = function (props, state) {
    activeWidgets.add(this);
    const vnode = origRender.call(this, props, state);
    if (!feState.handlesActive || !vnode) {
        return vnode;
    }

    const customLabel = formatLabelForWidget(state.id, state.icon);
    if (customLabel) {
        replaceLabelInVNode(vnode, customLabel);
    }
    return vnode;
};

const helper = new DataStoreHelper();
for (const k of Object.keys(feState)) {
    helper.addPropertyListener(["PlanCoFVD"], k, (val) => {
        feState[k] = val;
        for (const w of activeWidgets) {
            try {
                w.forceUpdate();
            } catch (_) {
                activeWidgets.delete(w);
            }
        }
    });
}
helper.getAllPropertiesNow();
