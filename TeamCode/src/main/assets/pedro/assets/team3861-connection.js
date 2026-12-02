// "A tuning client is already connected" fix for every tuner (user, Nov 27 2026). The robot allows one AutoTune
// page at a time. If an earlier page lost its network (PIA, Wi-Fi switching, a closed laptop), the robot may never
// hear it close, and every new page used to end in "Something went wrong" until the robot app restarted. Now a
// banner explains it and offers Take over, which asks the robot (port 10159) to drop the stale connection.
(() => {
    "use strict";
    const Base = window.WebSocket;
    let shown = false;

    function banner() {
        if (shown) return;
        shown = true;
        const b = document.createElement("div");
        b.className = "tw3-banner";
        const text = document.createElement("span");
        text.textContent = "The robot is still holding an earlier tuner page (probably one that lost its network), so it refused this one.";
        const take = document.createElement("button");
        take.type = "button";
        take.textContent = "Take over";
        take.addEventListener("click", async () => {
            take.disabled = true;
            take.textContent = "Taking over…";
            try {
                const r = await fetch(`http://${location.hostname}:10159/release`, { method: "POST" });
                const j = await r.json();
                text.textContent = j.result === "failed" ? "The robot couldn't release it. Restart the Robot Controller app." : "Released. Reloading…";
            } catch {
                text.textContent = "Couldn't reach the robot's helper (port 10159). Restart the Robot Controller app.";
            }
            setTimeout(() => location.reload(), 700);
        });
        const menu = document.createElement("button");
        menu.type = "button";
        menu.textContent = "Tune menu";
        menu.addEventListener("click", () => location.assign("/"));
        b.append(text, take, menu);
        document.body.prepend(b);
    }

    window.WebSocket = class extends Base {
        constructor(...args) {
            super(...args);
            const u = new URL(this.url);
            if (u.port !== "12649" || u.hostname !== location.hostname) return;
            this.addEventListener("close", (e) => {
                if (e.code === 1008 || /already connected/i.test(e.reason || "")) banner();
            });
        }
    };
})();
