(() => {
    "use strict";

    const revision = document.currentScript.dataset.version;
    const storageKey = "team3861.autotune.log." + revision;
    const maxEntries = 40;
    let entries = [];
    let panel;
    let list;

    try {
        const saved = JSON.parse(sessionStorage.getItem(storageKey));
        if (Array.isArray(saved)) {
            entries = saved.filter((entry) => typeof entry?.text === "string").slice(-maxEntries);
        }
    } catch {
        // Diagnostics still work for the current page when browser storage is blocked.
    }

    function appendLine(entry) {
        const line = document.createElement("li");
        line.classList.toggle("team-autotune-log-error", Boolean(entry.failed));
        line.textContent = entry.text;
        list.append(line);
    }

    function record(message, failed = false) {
        const time = new Date().toLocaleTimeString();
        const entry = { text: time + "  " + String(message).slice(0, 320), failed };
        entries.push(entry);
        if (entries.length > maxEntries) entries.shift();
        try {
            sessionStorage.setItem(storageKey, JSON.stringify(entries));
        } catch {
            // The in-memory log remains available.
        }
        if (!list) return;
        appendLine(entry);
        if (list.children.length > maxEntries) list.firstElementChild.remove();
        if (failed) panel.open = true;
        if (panel.open) list.scrollTop = list.scrollHeight;
    }

    document.addEventListener("DOMContentLoaded", () => {
        panel = document.createElement("details");
        panel.className = "team-autotune-log";
        const summary = document.createElement("summary");
        summary.textContent = "AutoTune log";
        list = document.createElement("ol");
        list.setAttribute("role", "log");
        list.setAttribute("aria-label", "AutoTune events");
        list.tabIndex = 0;
        entries.forEach(appendLine);
        panel.append(summary, list);
        panel.addEventListener("toggle", () => {
            if (panel.open) list.scrollTop = list.scrollHeight;
        });
        document.body.append(panel);
        if (entries.at(-1)?.failed) panel.open = true;
    }, { once: true });

    record("AutoTune " + revision + " loaded");

    const originalFetch = window.fetch;
    window.fetch = async function (input, init) {
        const url = typeof input === "string" ? input : input?.url ?? input?.href;
        const tunerList = url === "/api/tuners" || url === location.origin + "/api/tuners";
        if (!tunerList) return originalFetch.call(this, input, init);

        const started = performance.now();
        record("GET /api/tuners");
        try {
            const response = await originalFetch.call(this, input, init);
            const duration = Math.round(performance.now() - started);
            record("/api/tuners returned HTTP " + response.status + " in " + duration + " ms", !response.ok);
            if (response.ok) {
                response.clone().json().then((data) => {
                    if (Array.isArray(data)) record(data.length + " tuners received");
                    else record("Tuner list response is not an array", true);
                }).catch(() => record("Tuner list response is not valid JSON", true));
            }
            return response;
        } catch (error) {
            record("GET /api/tuners failed: " + error.message, true);
            throw error;
        }
    };

    const NativeWebSocket = window.WebSocket;
    function isTuningSocket(socket) {
        const url = new URL(socket.url);
        return url.port === "12649" && url.hostname === location.hostname;
    }

    window.WebSocket = class extends NativeWebSocket {
        constructor(...args) {
            super(...args);
            if (!isTuningSocket(this)) return;
            record("Opening tuning connection on port 12649");
            this.addEventListener("open", () => record("Tuning connection opened"));
            this.addEventListener("error", () => record("Tuning connection failed on port 12649", true));
            this.addEventListener("close", ({ code, reason }) => {
                record("Tuning connection closed (" + code + ")" + (reason ? ": " + reason : ""), code === 1006);
            });
            this.addEventListener("message", ({ data }) => {
                if (typeof data !== "string") return;
                let message;
                try {
                    message = JSON.parse(data);
                } catch {
                    record("Tuning server sent invalid JSON", true);
                    return;
                }
                if (message?.type === "error") {
                    record("Tuning error: " + (message.message || "No details from the hub"), true);
                    return;
                }
                if (typeof message?.type !== "string") {
                    record("Tuning message is missing its type", true);
                    return;
                }
                if (message.type === "confirm" && message.title?.startsWith("Review: ")) {
                    record(message.title + "\n" + message.message);
                    return;
                }
                const stage = message.inputs?.name ?? message.title ?? message.name;
                record("Received " + message.type + (stage ? ": " + stage : ""));
            });
        }

        send(data) {
            super.send(data);
            if (!isTuningSocket(this) || typeof data !== "string") return;
            try {
                const { type } = JSON.parse(data);
                if (typeof type === "string") record("Sent " + type);
            } catch {
                // Avoid dumping raw messages into the log.
            }
        }
    };

    window.addEventListener("error", (event) => {
        if (event.message) record("Page error: " + event.message, true);
    });
    window.addEventListener("unhandledrejection", (event) => {
        record("Page error: " + (event.reason?.message || "Uncaught promise rejection"), true);
    });
})();
