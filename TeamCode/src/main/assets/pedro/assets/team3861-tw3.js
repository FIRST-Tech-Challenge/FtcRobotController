// Three Wheel Tuner page (user, Nov 27 2026). The robot sends each screen as an inputs request whose description
// starts with "team3861-tw3:" + JSON; this script draws those screens instead of Pedro's forms (only the final
// results stay Pedro's own screen). Layout (user's design): two rows of step cards (Calibrate, Refine), the current
// step on the left, and a big robot drawing on the right that carries the setup numbers: tape measures as dimension
// lines to each pod, encoder names at the pods, wheel sizes next to the wheels. Live numbers come from the robot's
// side feed on port 10159 while a measurement runs.
(() => {
    "use strict";

    const prefix = "team3861-tw3:";
    const root = document.getElementById("root");
    if (!root) return;
    const deck = document.createElement("main");
    deck.className = "three-wheel-deck tw3-deck";
    deck.hidden = true;
    root.before(deck);

    const rows = [
        ["Calibrate", { SETUP: "Setup", FORWARD: "Forward", STRAFE: "Strafe", TURN: "Turn", RESULTS: "Results" }],
        ["Refine (optional)", { LOOP3: "Loop 3: fwd · 90 · strafe", REFINED: "Refined" }],
    ];
    const labels = Object.assign({}, rows[0][1], rows[1][1]);
    let page, request, socket, sending = false, direction = "normal", autoStart = false;
    let robotLog = [], live = null, liveTimer = null, liveFailures = 0, pendingStep = null;
    let outputFormat = "3x";   // results code block format: "3x" = this team's ThreeWheelConfig (default), "2x" = stock Pedro

    const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
    function button(text, action, primary = false) {
        const b = el("button", primary ? "three-wheel-primary" : "", text);
        b.type = "button";
        b.addEventListener("click", action);
        return b;
    }
    const num = (v, d = 2) => (v == null || Number.isNaN(Number(v)) ? "—" : Number(v).toFixed(d));
    const round4 = (v) => (v == null ? "" : String(Math.round(Number(v) * 10000) / 10000));

    function send(type, values) {
        if (sending || socket?.readyState !== WebSocket.OPEN || !request) return;
        sending = true;
        socket.send(JSON.stringify({ type, requestId: request.requestId, ...(values && { values }) }));
        deck.querySelectorAll("button, input").forEach((b) => { b.disabled = true; });
    }
    function submit(action, extra = {}) {
        const all = { Action: action, ...extra }, answer = {};
        for (const f of request?.inputs?.fields || []) if (Object.hasOwn(all, f.name)) answer[f.id] = all[f.name];
        send("inputs", answer);
    }

    // ---- live numbers from the robot's side feed ----
    function startLive() {
        if (liveTimer) return;
        liveFailures = 0;
        const port = page?.livePort || 10159;
        liveTimer = setInterval(async () => {
            try {
                const r = await fetch(`http://${location.hostname}:${port}/live`, { cache: "no-store" });
                live = await r.json();
                liveFailures = 0;
            } catch { liveFailures++; live = null; }
            renderLive();
        }, 150);
    }
    function stopLive() { clearInterval(liveTimer); liveTimer = null; live = null; }

    // ---- packets ----
    const legOf = (name) => {
        const n = name || "";
        if (/^(Forward|Strafe|Scale): leg \d+/.test(n)) return "mark" + n.match(/leg (\d+)/)[1] + "/" + ((n.match(/of (\d+)/) || [0, 6])[1]);
        if (/^Loop [13]$/.test(n)) return "loop";
        return / out$/.test(n) ? "out" : /back to start$/.test(n) ? "back" : "turn";
    };
    const isTune = (ws) => new URL(ws.url).port === "12649" && new URL(ws.url).hostname === location.hostname;
    const clean = new WeakSet();
    const Base = window.WebSocket;
    window.WebSocket = class extends Base {
        constructor(...args) {
            super(...args);
            if (!isTune(this)) return;
            this.addEventListener("message", (e) => onPacket(this, e), { capture: true });
            this.addEventListener("close", () => {
                if (this !== socket || !page || page.phase === "complete") return;
                stopLive();
                page = { ...page, phase: "disconnected" };
                render();
            });
        }
    };

    function onPacket(connection, event) {
        if (clean.has(event)) return;
        let packet;
        try { packet = JSON.parse(event.data); } catch { return; }
        const d = packet.inputs?.description;
        if (typeof d === "string" && d.startsWith(prefix)) {
            const data = JSON.parse(d.slice(prefix.length));
            if (socket !== connection || page?.step !== data.step) direction = "normal";
            socket = connection;
            page = data;
            if (Array.isArray(page.log)) robotLog = page.log;
            request = packet;
            sending = false;
            stopLive();
            packet.inputs.description = page.instruction || "";
            const copy = new MessageEvent("message", { data: JSON.stringify(packet) });
            clean.add(copy);
            event.stopImmediatePropagation();
            socket.dispatchEvent(copy);
            if (pendingStep && page.phase === "steps") {   // a card clicked on Results or a Prepare screen
                const k = pendingStep;
                pendingStep = null;
                render();
                submit(k);
                return;
            }
            pendingStep = null;
            render();
            return;
        }
        if (socket !== connection || !page) return;
        sending = false;
        request = packet;
        if (packet.type === "confirm") {
            if (autoStart) {   // one Start: the robot's own ready screen is answered for you, and the next leg starts itself
                autoStart = false;
                send("confirm");
                page = { ...page, phase: "measuring", leg: legOf(packet.title), title: packet.title };
            } else {
                page = { ...page, phase: "confirm", title: packet.title, message: packet.message };
            }
        } else if (packet.type === "opModeRunning") {
            page = { ...page, phase: "measuring", title: packet.name, leg: legOf(packet.name) };
            startLive();
        } else if (packet.type === "complete") {
            stopLive();
            page = { ...page, phase: "complete" };
        } else if (packet.type === "error") {
            stopLive();
            page = { ...page, phase: "error", instruction: packet.message };
        }
        render();
    }

    // ---- step cards: two rows ----
    function cards() {
        const s = page.set || {};
        const done = { SETUP: !!page.set };
        for (const k of ["FORWARD", "STRAFE", "TURN", "LOOP3"]) done[k] = !!s[k];
        const needs = { STRAFE: done.FORWARD ? "" : "Needs Forward", TURN: done.FORWARD && done.STRAFE ? "" : "Needs Forward and Strafe",
            RESULTS: done.FORWARD && done.STRAFE ? "" : "Needs Forward and Strafe", REFINED: done.FORWARD || done.TURN || done.LOOP3 ? "" : "Needs a measurement" };
        const box = el("div", "tw3-rows");
        for (const [rowName, items] of rows) {
            const row = el("div", "tw3-row");
            row.append(el("div", "tw3-row-name", rowName));
            const nav = el("nav", "three-wheel-cards tw3-cards");
            for (const [key, label] of Object.entries(items)) {
                const current = key === page.step;
                const card = button(label, () => {
                    if (page.phase === "steps") return submit(key);
                    pendingStep = key;                  // from Results or Prepare: back to the steps, then open this card
                    submit("back", { Direction: direction });
                });
                card.classList.add("three-wheel-step");
                card.dataset.state = current ? "current" : done[key] ? "saved" : "ready";
                card.disabled = !["steps", "results", "prepare"].includes(page.phase) || !!needs[key] || (key === page.step && page.phase !== "steps");
                card.append(el("small", "three-wheel-step-status", current ? "Current step" : done[key] ? "Saved" : needs[key] || "Ready"));
                const value = key === "SETUP" ? (page.set ? `lines ${page.set.distance} in · ${page.set.turns} turns` : "") : s[key];
                if (value) card.append(el("span", "three-wheel-step-value", value));
                nav.append(card);
            }
            row.append(nav);
            box.append(row);
        }
        return box;
    }

    // ---- the robot drawing, carrying the setup numbers ----
    // Robot frame: +X forward = up on screen, +Y left = left on screen. k pixels per inch.
    const setupInputs = new Map();   // field name start -> input element (Setup only)
    function drawing(editable) {
        const s = page.set || {};
        const field = (start) => (request?.inputs?.fields || []).find((f) => f.name.startsWith(start));
        const val = (start, fallback) => (editable ? field(start)?.defaultValue : fallback);
        const ly = Number(val("Left pod Y", s.tapeLeftY) ?? 2.72), ry = Number(val("Right pod Y", s.tapeRightY) ?? -2.99);
        const sx = Number(val("Strafe pod X", s.tapeStrafeX) ?? -7.19);
        const W = 540, H = 470, cx = 270, cy = 200, k = 12, half = 96;
        const L = { x: cx - ly * k, y: cy }, R = { x: cx - ry * k, y: cy }, S = { x: cx, y: cy - sx * k };
        // where each value sits (outside the robot), and the point on the drawing it points at
        const spots = {
            "Left pod encoder": { x: cx - half - 150, y: cy - 62, w: 110, label: "left encoder", to: L, shown: s.leftName || "" },
            "Left pod Y": { x: cx - half - 150, y: cy - 4, w: 110, label: "left pod Y (in, + left)", to: { x: (cx + L.x) / 2, y: cy + 30 }, shown: num(s.tapeLeftY, 4) },
            "Right pod encoder": { x: cx + half + 40, y: cy - 62, w: 110, label: "right encoder", to: R, shown: s.rightName || "" },
            "Right pod Y": { x: cx + half + 40, y: cy - 4, w: 110, label: "right pod Y (in)", to: { x: (cx + R.x) / 2, y: cy + 30 }, shown: num(s.tapeRightY, 4) },
            "Strafe pod X": { x: cx + half + 40, y: cy + 54, w: 110, label: "strafe pod X (in, - back)", to: { x: cx + 18, y: (cy + S.y) / 2 }, shown: num(s.tapeStrafeX, 4) },
            "Strafe pod encoder": { x: cx - 55, y: cy + half + 26, w: 110, label: "strafe encoder", to: S, shown: s.strafeName || "" },
            "Drive wheel diameter": { x: cx - half - 150, y: cy - half - 26, w: 110, label: "drive wheel (mm)", to: { x: cx - half - 6, y: cy - half + 22 }, shown: num(s.driveWheelMm, 0) },
            "Pod wheel diameter": { x: cx - half - 150, y: cy + half + 26, w: 110, label: "pod wheel (mm)", to: { x: L.x - 6, y: cy + 10 }, shown: num(s.podWheelMm, 0) },
            "Encoder counts per turn": { x: cx + half + 40, y: cy + half + 26, w: 110, label: "counts / turn", to: { x: R.x + 6, y: cy + 10 }, shown: num(s.countsPerRev, 0) },
        };
        const leaders = Object.values(spots).map((p) => {
            const fromX = p.x + p.w / 2 < cx ? p.x + p.w : p.x, fromY = p.y + 20;
            const fx = p.y > cy + half ? p.x + p.w / 2 : fromX, fy = p.y > cy + half ? p.y : fromY;
            return `<line x1="${fx}" y1="${fy}" x2="${p.to.x}" y2="${p.to.y}" stroke="#9aa9c2" stroke-width="1"/>`;
        }).join("");
        const box = el("div", "tw3-drawing");
        box.style.width = W + "px";
        box.style.height = H + "px";
        box.innerHTML = `
<svg viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" xmlns="http://www.w3.org/2000/svg" aria-hidden="true">
  <defs><marker id="tw3a" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="#2456be"/></marker></defs>
  ${leaders}
  <rect x="${cx - half}" y="${cy - half}" width="${2 * half}" height="${2 * half}" rx="14" fill="#edf1f7" stroke="#8292ac" stroke-width="2"/>
  <text x="${cx}" y="${cy - half + 16}" text-anchor="middle" font-size="12" fill="#475a77">▲ front</text>
  ${[[-1, -1], [1, -1], [-1, 1], [1, 1]].map(([a, b]) => `<rect x="${a < 0 ? cx - half - 12 : cx + half}" y="${cy + b * (half - 30) - 20}" width="12" height="40" rx="4" fill="#495976"/>`).join("")}
  <line x1="${cx - 6}" y1="${cy}" x2="${cx + 6}" y2="${cy}" stroke="#172943"/><line x1="${cx}" y1="${cy - 6}" x2="${cx}" y2="${cy + 6}" stroke="#172943"/>
  <rect x="${L.x - 5}" y="${cy - 12}" width="10" height="24" rx="3" fill="#2456be"/>
  <rect x="${R.x - 5}" y="${cy - 12}" width="10" height="24" rx="3" fill="#2456be"/>
  <rect x="${cx - 12}" y="${S.y - 5}" width="24" height="10" rx="3" fill="#2456be"/>
  <line x1="${cx}" y1="${cy + 30}" x2="${L.x}" y2="${cy + 30}" stroke="#2456be" marker-start="url(#tw3a)" marker-end="url(#tw3a)"/>
  <line x1="${cx}" y1="${cy + 30}" x2="${R.x}" y2="${cy + 30}" stroke="#2456be" marker-start="url(#tw3a)" marker-end="url(#tw3a)"/>
  <line x1="${cx + 18}" y1="${cy}" x2="${cx + 18}" y2="${S.y}" stroke="#2456be" marker-start="url(#tw3a)" marker-end="url(#tw3a)"/>
  <line x1="${L.x}" y1="${cy + 13}" x2="${L.x}" y2="${cy + 36}" stroke="#2456be" stroke-dasharray="2 2"/>
  <line x1="${R.x}" y1="${cy + 13}" x2="${R.x}" y2="${cy + 36}" stroke="#2456be" stroke-dasharray="2 2"/>
</svg>`;
        for (const [start, p] of Object.entries(spots)) {
            const tag = el("label", "tw3-tag");
            tag.style.left = p.x + "px";
            tag.style.top = p.y + "px";
            tag.style.width = p.w + "px";
            tag.append(el("span", "", p.label));
            if (editable && field(start)) {
                const f = field(start), inp = document.createElement("input");
                inp.type = f.type === "STRING" ? "text" : "number";
                if (inp.type === "number") inp.step = "any";
                inp.value = f.type === "STRING" ? f.defaultValue ?? "" : round4(f.defaultValue);
                setupInputs.set(start, [f, inp]);
                tag.append(inp);
            } else {
                tag.append(el("b", "", p.shown));
            }
            box.append(tag);
        }
        if (s.specTicksPerInch) {
            const spec = el("div", "tw3-spec", `wheel spec: ${num(s.specTicksPerInch, 1)} ticks/in`);
            spec.style.left = cx + half + 40 + "px";
            spec.style.top = cy + half + 72 + "px";
            box.append(spec);
        }
        // direction arrows: pick which way "out" is (Forward / Strafe)
        if (page.phase === "prepare" && (page.step === "FORWARD" || page.step === "STRAFE")) {
            const side = page.step === "STRAFE";
            const arrows = side ? [[cx - half - 92, cy - half + 4, "← Left", "normal"], [cx + half + 18, cy - half + 4, "Right →", "reverse"]]
                : [[cx - 46, cy - half - 44, "↑ Forward", "normal"], [cx - 52, cy + half + 68, "↓ Backward", "reverse"]];
            for (const [x, y, name, value] of arrows) {
                const b = button(name, () => { direction = value; render(); }, value === direction);
                b.classList.add("tw3-arrow");
                b.setAttribute("aria-pressed", String(value === direction));
                b.style.left = x + "px";
                b.style.top = y + "px";
                box.append(b);
            }
        }
        if (page.step === "TURN" || page.step === "LOOP3") {
            const note = el("div", "tw3-spec", page.step === "TURN" ? `⟲ ${s.turns ?? 3} turns counterclockwise (checks your tape spacing)`
                : "fwd ~48 · turn ~90 · strafe back · turn back");
            note.style.left = cx - 150 + "px";
            note.style.top = cy - half - 30 + "px";
            note.style.width = "300px";
            note.style.textAlign = "center";
            box.append(note);
        }
        return box;
    }

    // ---- the current step ----
    function work() {
        const box = el("section", "three-wheel-control tw3-work");
        const actions = el("div", "three-wheel-actions");
        const label = labels[page.step] || page.step;
        const s = page.set || {};
        const dist = s.distance ?? 48, turns = s.turns ?? 3;
        const note = (t) => { if (t) box.append(el("p", "three-wheel-status", t)); };
        const p = (t) => box.append(el("p", "", t));
        if (page.phase === "setup") {
            box.append(el("h2", "", "Setup"));
            note("Check the numbers on the robot drawing and below, then Continue. Changing a tape measure, encoder, distance or turns starts a new set (the old one is kept).");
            const form = el("form", "tw3-setup");
            const row = el("fieldset", "tw3-setup-row");
            row.append(el("legend", "", "Moves"));
            for (const [start, short] of [["Line distance", "Line distance (in)"], ["Forward round trips", "Forward round trips"], ["Strafe round trips", "Strafe round trips"], ["Turns for the turn step", "Turns"]]) {
                const f = (request?.inputs?.fields || []).find((x) => x.name.startsWith(start));
                if (!f) continue;
                const lab = el("label", "", short), inp = document.createElement("input");
                inp.type = "number"; inp.step = "any"; inp.value = round4(f.defaultValue);
                setupInputs.set(start, [f, inp]);
                lab.append(inp);
                row.append(lab);
            }
            form.append(row);
            form.addEventListener("submit", (e) => {
                e.preventDefault();
                const answer = {};
                for (const [f, inp] of setupInputs.values()) answer[f.id] = f.type === "STRING" ? inp.value.trim() : Number(inp.value);
                send("inputs", answer);
            });
            const go = el("button", "three-wheel-primary", "Continue");
            go.type = "submit";
            form.append(go);
            box.append(form);
        } else if (page.phase === "steps") {
            box.append(el("h2", "", "Next: " + label));
            note(page.instruction);
            actions.append(button(page.step === "RESULTS" || page.step === "REFINED" ? "Show Pedro's numbers" : "Do " + label, () => submit(page.step), true));
        } else if (page.phase === "prepare") {
            box.append(el("h2", "", label));
            note(page.instruction);
            const start = (extra) => button("Start", () => { autoStart = true; submit("start", extra); }, true);
            if (page.step === "TURN") {
                p(`Turn the robot ${turns} full turns counterclockwise, stop on your mark, then click Stop.`);
                actions.append(start({}));
            } else if (page.step === "LOOP3") {
                p('Put the robot in the start mark. Start, then: forward ~48 in, turn ~90 left, strafe back to the start, turn back ~90. End in the start mark facing the way you started, then click Stop.');
                actions.append(start({}));
            } else {
                const trips = page.step === "STRAFE" ? s.strafeTrips ?? 2 : s.forwardTrips ?? 3;
                p(`Two lines ${dist} in apart. Pick which way "out" is with the arrows on the drawing. Line up the same point on the robot (${page.step === "STRAFE" ? "a side edge" : "the front edge"}) with the start line. Start, push to the far line and click On mark, push back and click On mark: ${trips} round trips, ${2 * trips} clicks.`);
                p("Sliding back and forth on the way doesn't matter; only where the robot sits when you click.");
                actions.append(start({ Direction: direction }));
            }
            actions.append(button("Choose another step", () => submit("back", { Direction: direction })));
        } else if (page.phase === "confirm") {
            box.append(el("h2", "", page.title || label));
            p(page.message || "");
            actions.append(button("Start", () => send("confirm"), true));
        } else if (page.phase === "measuring") {
            const side = page.step === "STRAFE";
            const way = direction === "reverse" ? (side ? "right" : "backward") : (side ? "left" : "forward");
            const leg = page.leg || "";
            if (leg === "out") {
                box.append(el("h2", "", `${label}: move ${way} ${dist} in`));
                actions.append(button("Out", () => { autoStart = true; send("stopOpMode"); }, true));
            } else if (leg === "back") {
                box.append(el("h2", "", `${label}: move back to the start mark`));
                actions.append(button("Back", () => send("stopOpMode"), true));
            } else if (leg.startsWith("mark")) {
                const [n, total] = leg.slice(4).split("/").map(Number);
                box.append(el("h2", "", `${label} leg ${n} of ${total}: move to the ${n % 2 ? "far" : "start"} line`));
                actions.append(button("On mark", () => { if (n < total) autoStart = true; send("stopOpMode"); }, true));
            } else if (leg === "loop") {
                box.append(el("h2", "", `${label}: drive the loop, end in the start mark`));
                p("The live numbers below are from the start mark at the current settings: they should read near 0, 0, 0° when you're back.");
                actions.append(button("Stop", () => send("stopOpMode"), true));
            } else {
                box.append(el("h2", "", `Turn ${turns} full turns counterclockwise`));
                actions.append(button("Stop", () => send("stopOpMode"), true));
            }
            box.append(el("div", "tw3-live", "Waiting for live numbers…"));
        } else if (page.phase === "results") {
            const r = page.pending || {};
            const refined = page.step === "REFINED";
            box.append(el("h2", "", refined ? "Refined: Pedro's numbers, checked against Loop 3" : "Results: Pedro's numbers"));
            p("Ticks per inch from: " + (r.source || "—") + ". Turn from your spin with the tape spacing. Pod positions from your tape. Change = new vs this robot's TeleOp now.");
            const t = el("table", "tw3-results");
            const head = el("tr");
            for (const h of ["Setting", "TeleOp now", "New", "Change"]) head.append(el("th", "", h));
            t.append(head);
            for (const row of r.rows || []) {
                const tr = el("tr");
                row.forEach((v, i) => tr.append(el(i ? "td" : "th", "", v)));
                if (row[1] !== row[2]) tr.classList.add("tw3-changed");
                const pct = parseFloat(row[3]);
                if (!Number.isNaN(pct) && Math.abs(pct) >= 1) tr.classList.add("tw3-big");
                t.append(tr);
            }
            box.append(t);
            const ul = el("ul", "tw3-checks");
            const checks = r.checks || [];
            const loopFirst = refined ? [...checks.filter((c) => /Loop 3/.test(c)), ...checks.filter((c) => !/Loop 3/.test(c))] : checks;
            if (refined && !checks.some((c) => /Loop 3/.test(c))) ul.append(el("li", "", "No Loop 3 recorded yet: run Loop 3 to check these numbers."));
            for (const c of loopFirst) ul.append(el("li", "", c));
            box.append(ul);
            const a = el("a", "three-wheel-primary tw3-download", "Download the report (.txt)");
            a.href = `http://${location.hostname}:${page.livePort || 10159}/results.txt`;
            actions.append(a, button("Back to steps", () => submit("back"), true));
        } else if (page.phase === "review") {
            box.append(el("h2", "", "Review " + label));
            box.append(el("p", "three-wheel-reading", page.pending?.summary || ""));
            const ul = el("ul", "tw3-checks");
            for (const c of page.pending?.checks || []) ul.append(el("li", "", c));
            box.append(ul);
            actions.append(button("Save", () => submit("save"), true));
            actions.append(button("Redo", () => submit("restart")));
            actions.append(button("Don't save", () => submit("back")));
        } else if (page.phase === "complete") {
            box.append(el("h2", "", "Pedro's numbers"));
            p("Below: the code and the values, ready to share. The full report is saved on the Control Hub in FIRST/team3861.");
            const a = el("a", "three-wheel-primary tw3-download", "Download the report (.txt)");
            a.href = `http://${location.hostname}:${page.livePort || 10159}/results.txt`;
            actions.append(a);
        } else {
            box.append(el("h2", "", page.phase === "disconnected" ? "Connection interrupted" : "Measurement stopped"));
            note(page.phase === "error" ? page.instruction : "Reopen the tuner to continue; saved steps are kept.");
            actions.append(button("Tune menu", () => location.assign("/"), true));
        }
        box.append(actions);
        return box;
    }

    function renderLive() {
        const box = deck.querySelector(".tw3-live");
        if (!box) return;
        if (!live) { box.textContent = liveFailures > 10 ? "No live numbers from the robot (port 10159)." : "Waiting for live numbers…"; return; }
        if (!live.active) { box.textContent = "Starting…"; return; }
        const c = live.counts || [0, 0, 0];
        const f = (v, d = 1) => (v >= 0 ? "+" : "") + v.toFixed(d);
        let t = `Pod counts  L ${c[0]}   R ${c[1]}   S ${c[2]}`;
        if (live.x != null) {
            t += `\n${live.fromStart ? "From the start mark: " : ""}x ${f(live.x, 2)} in   y ${f(live.y, 2)} in${live.strafeCalibrated ? "" : " (strafe not calibrated yet)"}   heading ${f(live.heading)}°`;
            if (page.leg === "turn") t += `   (${(live.heading / 360).toFixed(2)} turns, using your tape spacing)`;
        }
        box.textContent = t;
    }

    // the code to share: one constants block with a 2.x/3.x format selector (3.x default), plus plain JSON, each with Copy
    function codeBlocks(r) {
        const box = el("section", "tw3-codes");
        const addBlock = (title, text, extra) => {
            if (!text) return;
            const part = el("div", "tw3-code");
            const top = el("div", "tw3-code-top");
            top.append(el("b", "", title));
            if (extra) top.append(extra);
            const area = document.createElement("textarea");
            area.readOnly = true;
            area.value = text;
            area.rows = Math.min(16, text.split("\n").length + 1);
            top.append(button("Copy", (e) => {
                area.select();
                let ok = false;
                try { ok = document.execCommand("copy"); } catch {}
                if (!ok && navigator.clipboard) navigator.clipboard.writeText(text).then(() => {}, () => {});
                e.target.textContent = "Copied";
                setTimeout(() => { e.target.textContent = "Copy"; }, 1500);
            }));
            part.append(top, area);
            box.append(part);
        };
        const formats = [
            ["3x", "3.x (this team)", "This team's Pedro (ThreeWheelConfig)", r.team],
            ["2x", "2.x (stock Pedro)", "Stock Pedro Pathing (Constants.java)", r.stock],
        ];
        const chosen = formats.find((f) => f[0] === outputFormat) || formats[0];
        const seg = el("div", "tw3-format");
        for (const [id, short] of formats) {
            const b = button(short, () => { if (outputFormat !== id) { outputFormat = id; render(); } });
            b.classList.toggle("tw3-format-active", outputFormat === id);
            b.setAttribute("aria-pressed", String(outputFormat === id));
            seg.append(b);
        }
        addBlock(chosen[2], chosen[3], seg);
        addBlock("Plain values (JSON)", r.json);
        return box;
    }

    function logBox() {
        const box = el("section", "three-wheel-robot-log");
        box.append(el("h3", "", "Robot log"));
        const pre = el("pre", "", robotLog.length ? robotLog.join(String.fromCharCode(10)) : "Nothing logged since the robot app started.");
        box.append(pre);
        requestAnimationFrame(() => { pre.scrollTop = pre.scrollHeight; });
        return box;
    }

    function render() {
        if (!page) return;
        deck.hidden = false;
        deck.replaceChildren();
        setupInputs.clear();
        const header = el("header", "three-wheel-header");
        header.append(el("h1", "", "Three Wheel Tuner"));
        if (page.robot) header.append(el("div", "tw3-robot", "Robot: " + page.robot));
        const h = el("div", "three-wheel-actions");
        if (page.phase === "steps") h.append(button("Setup", () => submit("SETUP")));
        h.append(button("Tune menu", () => location.assign("/")));
        header.append(h);
        deck.append(header, cards());
        root.classList.add("three-wheel-native-hidden");   // everything is drawn in our frame
        const w = el("div", "tw3-main");
        const codes = page.phase === "results" ? codeBlocks(page.pending || {}) : null;
        const editable = page.phase === "setup";
        const left = work();
        w.append(left);
        if (page.phase === "results") w.classList.add("tw3-wide"); else w.append(drawing(editable));
        deck.append(w);
        if (codes) deck.append(codes);
        deck.append(logBox());
        renderLive();
    }
})();
