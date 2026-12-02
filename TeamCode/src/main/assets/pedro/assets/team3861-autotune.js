(() => {
    "use strict";

    const script = document.currentScript;
    const badge = document.createElement("div");
    badge.className = "team-autotune-version";
    badge.textContent = `3861 AutoTune ${script.dataset.version}`;
    document.body.append(badge);

    // Three Wheel Tuner moves between separate input screens. Keep their drafts
    // together for this browser tab and Control Hub.
    const storageKey = "team3861.autotune.three-wheel.distances.v1";
    const fieldsByScreen = new Map([
        ["Encoder Resolution Identification", new Map([["Distance", "push"]])],
        ["Physical Reference Measurements", new Map([
            ["Distance between left and right pods (inches)", "separation"],
            ["Strafe pod distance from robot center (inches)", "strafeOffset"],
        ])],
    ]);

    // Values from the BetaBot tape offsets in pedro/Constants.java, in inches.
    const betaBotDistances = { push: "48", separation: "5.71", strafeOffset: "7.19" };
    const inputsByForm = new WeakMap();
    let drafts = {};

    try {
        drafts = JSON.parse(sessionStorage.getItem(storageKey)) || {};
    } catch {
        // The current page can still remember values if storage is unavailable.
    }

    function remember() {
        try {
            sessionStorage.setItem(storageKey, JSON.stringify(drafts));
        } catch {
            // Keep the in-memory draft for this page.
        }
    }

    function restore(inputs) {
        for (const [input, key] of inputs) {
            if (typeof drafts[key] === "string") input.value = drafts[key];
        }
    }

    function connectForm(form) {
        const heading = form.closest("main")?.querySelector("h2")?.textContent?.trim();
        const fields = fieldsByScreen.get(heading);
        if (!fields) return;

        const inputs = new Map();
        for (const input of form.querySelectorAll('input[type="number"]')) {
            const label = input.closest("label")?.querySelector("span")?.textContent?.trim();
            const key = fields.get(label);
            if (key) inputs.set(input, key);
        }
        if (inputs.size !== fields.size) return;

        const previous = inputsByForm.get(form);
        if (previous && [...inputs.keys()].every((input) => previous.has(input))) return;
        inputsByForm.set(form, inputs);
        restore(inputs);

        let preset = form.querySelector(".team-autotune-preset");
        if (!preset) {
            preset = document.createElement("button");
            preset.type = "button";
            preset.className = "team-autotune-preset";
            preset.textContent = "Load BetaBot distances";
            preset.addEventListener("click", () => {
                drafts = { ...betaBotDistances };
                remember();
                restore(inputsByForm.get(form));
            });
            form.querySelector('button[type="submit"]').before(preset);
        }
    }

    const root = document.querySelector("#root");
    root.addEventListener("input", ({ target }) => {
        const key = inputsByForm.get(target.form)?.get(target);
        if (key) {
            drafts[key] = target.value;
            remember();
        }
    });

    function connectForms() {
        root.querySelectorAll("form").forEach(connectForm);
    }

    // The upstream tuner mounts and replaces forms as the robot advances.
    new MutationObserver(connectForms).observe(root, { childList: true, subtree: true });
    connectForms();
})();

(() => {
    "use strict";

    const root = document.querySelector("#root");
    const prefix = "team3861-three-wheel:";
    const labels = {
        SETUP: "Setup", LEFT: "Left pod", RIGHT: "Right pod", STRAFE: "Strafe",
        LEFT_OFFSET: "Left offset", RIGHT_OFFSET: "Right offset", TURN: "Turn multiplier"
    };
    const pushes = ["LEFT", "RIGHT", "STRAFE"];
    const offsets = ["LEFT_OFFSET", "RIGHT_OFFSET"];
    const deck = element("section", "three-wheel-deck");
    deck.hidden = true;
    root.before(deck);

    let page;
    let request;
    let socket;
    let direction;
    let restart = false;
    let sending = false;
    let historyIndex = 0;

    function element(tag, name, text) {
        const item = document.createElement(tag);
        if (name) item.className = name;
        if (text) item.textContent = text;
        return item;
    }

    function button(text, action, prominent = false) {
        const item = element("button", prominent ? "three-wheel-primary" : "", text);
        item.type = "button";
        item.addEventListener("click", action);
        return item;
    }

    function send(type, values) {
        if (sending || socket?.readyState !== WebSocket.OPEN || !request) return;
        sending = true;
        socket.send(JSON.stringify({ type, requestId: request.requestId, ...(values && { values }) }));
        deck.querySelectorAll("button").forEach((control) => { control.disabled = true; });
    }

    function submit(action, values = {}) {
        const inputs = { Action: action, ...values };
        const answer = {};
        for (const field of request?.inputs?.fields || []) {
            if (Object.hasOwn(inputs, field.name)) answer[field.id] = inputs[field.name];
        }
        send("inputs", answer);
    }

    function hide() {
        socket = undefined;
        page = undefined;
        restart = false;
        deck.hidden = true;
        root.classList.remove("three-wheel-native-hidden");
    }

    const tuneSocket = (ws) => new URL(ws.url).port === "12649" && new URL(ws.url).hostname === location.hostname;
    const InstrumentedWebSocket = window.WebSocket;
    const cleanEvents = new WeakSet();
    window.WebSocket = class extends InstrumentedWebSocket {
        constructor(...args) {
            super(...args);
            if (!tuneSocket(this)) return;
            this.addEventListener("message", (event) => handlePacket(this, event), { capture: true });
            this.addEventListener("close", () => {
                if (this !== socket || !page || page.phase === "complete") return;
                if (page.phase === "history-menu") {
                    hide();
                    return;
                }
                page = { ...page, phase: "disconnected" };
                render();
            });
        }
    };

    function handlePacket(connection, event) {
        if (cleanEvents.has(event)) return;
        let packet;
        try {
            packet = JSON.parse(event.data);
        } catch {
            return;
        }
        const description = packet.inputs?.description;
        if (typeof description === "string" && description.startsWith(prefix)) {
            const data = JSON.parse(description.slice(prefix.length));
            if (socket !== connection) {
                historyIndex = 0;
                restart = false;
                direction = "normal";
            }
            if (page?.step !== data.step) direction = "normal";
            socket = connection;
            page = data;
            if (page.phase !== "history" && page.phase !== "history-menu") historyIndex = 0;
            request = packet;
            sending = false;
            packet.inputs.description = page.instruction;
            const clean = new MessageEvent("message", { data: JSON.stringify(packet) });
            cleanEvents.add(clean);
            event.stopImmediatePropagation();
            socket.dispatchEvent(clean);
            if (restart && page.phase === "review") {
                restart = false;
                submit("restart");
                return;
            }
            restart = false;
            render();
            return;
        }
        if (socket !== connection || !page) return;
        sending = false;
        request = packet;
        if (packet.type === "opModeRunning") {
            page = { ...page, phase: "measuring", instruction: packet.name };
        } else if (packet.type === "confirm") {
            // Pedro asks "ready?" before every measurement. Our cards hid that screen, so the user never saw
            // its Continue button, and pressing Prepare again answered the wrong request (room #3913).
            page = { ...page, phase: "confirm", confirmTitle: packet.title, confirmMessage: packet.message };
        } else if (packet.type === "complete") {
            if (page.phase === "history-menu") hide();
            else page = { ...page, phase: "complete" };
        } else if (packet.type === "error") {
            page = { ...page, phase: "error", instruction: packet.message };
        }
        render();
    }

    function blocked(step, capture) {
        if (step === "SETUP") return "";
        if (!capture) return "Complete Setup first";
        if (pushes.includes(step)) return "";
        if (pushes.some((id) => !valid(id, capture))) return "Needs all three pushes";
        if (step === "TURN" && offsets.some((id) => !valid(id, capture))) return "Needs both offsets";
        return "";
    }

    function valid(step, capture) {
        const value = capture?.readings?.[step];
        return value && !value.stale;
    }

    function renderCards() {
        const cards = element("nav", "three-wheel-cards");
        cards.setAttribute("aria-label", "Calibration steps");
        for (const [key, label] of Object.entries(labels)) {
            const reading = page.capture?.readings?.[key];
            const reason = blocked(key, page.capture);
            const current = key === page.step;
            const saved = key === "SETUP" && page.capture || reading;
            const choosingStep = page.phase === "steps";
            const canSwitch = !current && ["prepare", "review"].includes(page.phase);
            const canChoose = (choosingStep || canSwitch) && !reason;
            const card = button(label, () => {
                if (choosingStep) submit(key);
                else submit("card:" + key, { Direction: direction });
            });
            card.classList.add("three-wheel-step");
            card.dataset.state = current ? "current" : reading?.stale ? "stale" : saved ? "saved" : "ready";
            card.disabled = !canChoose;
            if (current) card.setAttribute("aria-current", "step");
            const status = current ? (reading?.stale ? "Current step · needs redo" : "Current step") : reading?.stale ? "Needs a redo"
                : saved ? "Saved" : reason || "Ready";
            card.append(element("small", "three-wheel-step-status", status));
            if (reading?.summary) card.append(element("span", "three-wheel-step-value", reading.summary));
            else if (key === "SETUP" && page.capture) {
                card.append(element("span", "three-wheel-step-value", page.capture.distance + " in push"));
            }
            cards.append(card);
        }
        return cards;
    }

    function robotDiagram(picker) {
        const diagram = element("div", "three-wheel-diagram");
        const side = page.step === "STRAFE";
        const body = element("div", "three-wheel-robot", "Robot");
        for (const corner of ["fl", "fr", "rl", "rr"]) body.append(element("span", "three-wheel-tire tire-" + corner));
        if (["LEFT", "RIGHT", "STRAFE", "LEFT_OFFSET", "RIGHT_OFFSET"].includes(page.step)) {
            let pod = page.step === "STRAFE" ? "center" : page.step.startsWith("LEFT") ? "left" : "right";
            body.append(element("span", "three-wheel-pod pod-" + pod));
        }
        diagram.append(body);
        diagram.dataset.axis = side ? "strafe" : "forward";
        if (picker) {
            const names = side ? ["← Left", "Right →"] : ["↑ Forward", "↓ Backward"];
            for (const [index, value] of ["normal", "reverse"].entries()) {
                const control = button(names[index], () => {
                    direction = value;
                    const group = control.parentNode;
                    for (const arrow of group.querySelectorAll("button")) {
                        const active = arrow === control;
                        arrow.setAttribute("aria-pressed", String(active));
                        arrow.classList.toggle("three-wheel-primary", active);
                    }
                }, value === direction);
                control.classList.add("three-wheel-direction", "direction-" + value);
                control.setAttribute("aria-pressed", String(value === direction));
                diagram.append(control);
            }
        }
        return diagram;
    }

    function decimal(value) { return Number.isFinite(value) ? value.toFixed(8) : "—"; }

    function variables() {
        const capture = page.capture;
        const readings = capture?.readings || {};
        const preview = { ...readings, ...(page.pending && { [page.step]: page.pending }) };
        const push = (step) => !preview[step]?.stale ? preview[step]?.push : undefined;
        const offset = (step) => !preview[step]?.stale ? preview[step]?.offset : undefined;
        const left = push("LEFT");
        const right = push("RIGHT");
        const strafe = push("STRAFE");
        const turn = !preview.TURN?.stale ? preview.TURN?.multiplier : undefined;
        const leftOffset = offset("LEFT_OFFSET");
        const rightOffset = offset("RIGHT_OFFSET");
        const forward = left && right ? (1 / left.ticksPerInch + 1 / right.ticksPerInch) / 2 : undefined;
        const lateral = strafe && 1 / strafe.ticksPerInch;
        const encoderDirection = (reading) => reading ? (reading.direction < 0 ? "REVERSE" : "FORWARD") : "—";
        const strafeX = turn && lateral && leftOffset && rightOffset
            ? (leftOffset[1] + rightOffset[1]) / 2 * turn / lateral : undefined;
        const perStep = {
            SETUP: [
                ["leftEncoderName", capture?.ports?.[0]], ["rightEncoderName", capture?.ports?.[1]],
                ["strafeEncoderName", capture?.ports?.[2]]
            ],
            LEFT: [["leftEncoderDirection", encoderDirection(left)], ["forwardTicksToInches", decimal(forward)]],
            RIGHT: [["rightEncoderDirection", encoderDirection(right)], ["forwardTicksToInches", decimal(forward)]],
            STRAFE: [["strafeEncoderDirection", encoderDirection(strafe)], ["strafeTicksToInches", decimal(lateral)]],
            LEFT_OFFSET: [["leftPodY", leftOffset ? leftOffset[0].toFixed(2) + " in" : "—"]],
            RIGHT_OFFSET: [["rightPodY", rightOffset ? rightOffset[0].toFixed(2) + " in" : "—"]],
            TURN: [["turnTicksToRadians", decimal(turn)], ["strafePodX", strafeX === undefined ? "—" : strafeX.toFixed(2) + " in"]]
        };
        const panel = element("section", "three-wheel-variables");
        panel.append(element("h3", "", "Pedro Pathing variables"));
        const list = element("dl");
        for (const [key, value] of perStep[page.step] || []) {
            list.append(element("dt", "", key), element("dd", "", value ?? "—"));
        }
        panel.append(list);
        return panel;
    }

    function renderHistory() {
        const sets = page.history || [];
        const section = element("section", "three-wheel-history");
        section.append(element("h2", "", "Past measurements"));
        if (!sets.length) section.append(element("p", "", "No saved measurement sets for this robot profile."));
        else {
            const select = element("select");
            select.setAttribute("aria-label", "Measurement set");
            for (const [index, set] of sets.entries()) {
                const date = new Date(set.updatedAt).toLocaleString();
                const option = element("option", "", date + " · " + set.profile + " · " + (set.complete ? "Complete" : "Partial"));
                option.value = String(index);
                select.append(option);
            }
            select.value = String(historyIndex);
            select.addEventListener("change", () => { historyIndex = Number(select.value); render(); });
            const set = sets[historyIndex];
            const list = element("dl");
            for (const [key, label] of Object.entries(labels)) {
                const reading = set.readings?.[key];
                const text = key === "SETUP" ? set.distance + " in push" : reading?.summary || "No reading";
                list.append(element("dt", "", label), element("dd", "", text + (reading?.stale ? " · Needs a redo" : "")));
            }
            section.append(select, element("p", "", "AutoTune build " + set.build), list);
        }
        const back = page.phase === "history-menu" ? () => location.assign("/") : () => submit("back");
        section.append(button("Back", back));
        return section;
    }

    function showStatus(control, text) {
        if (!text) return;
        const message = element("p", "three-wheel-status", text);
        message.setAttribute("role", "status");
        control.append(message);
    }

    function renderWork() {
        const work = element("div", "three-wheel-work");
        const control = element("section", "three-wheel-control");
        const actions = element("div", "three-wheel-actions");
        const diagram = robotDiagram(page.phase === "prepare" && pushes.includes(page.step));
        const title = labels[page.step];

        if (page.phase === "steps") {
            control.append(element("h2", "", title));
            showStatus(control, page.instruction);
            const reason = blocked(page.step, page.capture);
            if (reason) showStatus(control, reason);
            else actions.append(button("Prepare this step", () => submit(page.step), true));
            if ([...pushes, ...offsets, "TURN"].every((step) => valid(step, page.capture))) {
                actions.append(button("View calibration result", () => submit("FINISH")));
            }
        } else if (page.phase === "new-set") {
            control.append(element("h2", "", "Start a new measurement set"));
            showStatus(control, page.instruction);
            actions.append(button("Start a new set", () => submit("new"), true), button("Keep current set", () => submit("back")));
        } else if (page.phase === "prepare") {
            control.append(element("h2", "", "Prepare " + title.toLowerCase()));
            const instruction = pushes.includes(page.step) ? "Push distance " + page.capture.distance + " in"
                : page.step === "TURN" ? "Rotate 360° counterclockwise" : "Rotate exactly 180° counterclockwise about the robot's center (not about the pod). Keep the center on the same spot the whole turn.";
            control.append(element("p", "", instruction));
            showStatus(control, page.instruction);
            actions.append(button("Prepare measurement", () => submit("start", { Direction: direction }), true));
            actions.append(button("Choose another step", () => submit("back", { Direction: direction })));
        } else if (page.phase === "confirm") {
            control.append(element("h2", "", page.confirmTitle || title));
            control.append(element("p", "", page.confirmMessage || ""));
            actions.append(button("Start", () => send("confirm"), true));
        } else if (page.phase === "measuring") {
            control.append(element("h2", "", page.instruction || title));
            const side = page.step === "STRAFE";
            const way = direction === "reverse" ? (side ? "right" : "backward") : (side ? "left" : "forward");
            control.append(element("p", "", pushes.includes(page.step)
                ? "Measuring. Push " + way + " " + page.capture.distance + " in, stop moving, then press Stop and review."
                : "Measuring. Make the turn, stop moving, then press Stop and review."));
            if (request?.canStop) {
                actions.append(button("Stop and review", () => send("stopOpMode"), true));
                actions.append(button("Restart this step", () => { restart = true; send("stopOpMode"); }));
            }
        } else if (page.phase === "review") {
            control.append(element("h2", "", "Review " + title.toLowerCase()));
            control.append(element("p", "three-wheel-reading", page.pending?.summary));
            actions.append(button("Save reading", () => submit("save"), true));
            actions.append(button("Restart this step", () => submit("restart")));
            actions.append(button("Keep saved readings", () => submit("back")));
        } else {
            control.append(element("h2", "", page.phase === "disconnected" ? "Connection interrupted" : "Measurement stopped"));
            showStatus(control, page.instruction && page.phase === "error" ? page.instruction : "Reopen Three Wheel Tuner to resume.");
            actions.append(button("Back to Tune menu", () => location.assign("/"), true));
        }
        control.append(actions);
        work.append(control, diagram, variables());
        return work;
    }

    function render() {
        if (!page) return;
        deck.hidden = false;
        deck.replaceChildren();
        const header = element("header", "three-wheel-header");
        header.append(element("h1", "", "Three Wheel Tuner"));
        const headerActions = element("div", "three-wheel-actions");
        if (page.phase === "steps") headerActions.append(button("Past measurements", () => submit("HISTORY")));
        if (["steps", "prepare", "review", "complete", "setup", "new-set"].includes(page.phase)) {
            headerActions.append(button("Tune menu", () => location.assign("/")));
        }
        header.append(headerActions);
        deck.append(header);
        const history = page.phase === "history" || page.phase === "history-menu";
        const native = page.phase === "setup" || page.phase === "complete";
        root.classList.toggle("three-wheel-native-hidden", !native);
        if (history) deck.append(renderHistory());
        else {
            deck.append(renderCards());
            if (!native) deck.append(renderWork());
        }
        deck.append(renderRobotLog());
    }

    // The robot's own tuner log: raw pod counts at the start and end of every step, what was calculated,
    // and every save or rejection with its reason. Newest at the bottom. Also kept on the Control Hub in
    // FIRST/team3861/autotune-log.txt.
    let robotLog = [];
    function renderRobotLog() {
        if (Array.isArray(page.log)) robotLog = page.log;
        const box = element("section", "three-wheel-robot-log");
        box.append(element("h3", "", "Robot log"));
        const body = element("pre", "", robotLog.length ? robotLog.join(String.fromCharCode(10)) : "No measurements logged since the robot app started.");
        box.append(body);
        requestAnimationFrame(() => { body.scrollTop = body.scrollHeight; });
        return box;
    }
})();
