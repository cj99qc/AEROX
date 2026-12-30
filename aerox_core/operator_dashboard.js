"use strict";
const el = id => document.getElementById(id);
const percent = v => typeof v === "number" ? (v * 100).toFixed(1) + "%" : "unknown";
let token = "", staff = false, session = 0, poll, player, events = [];
let cursor = 0, customer = "", pageRequest = 0, pendingStop = null, lastStop = 0;

function pause() {
  clearInterval(player);
  player = null;
  el("play").textContent = "Play";
}

function signOut() {
  session++;
  token = customer = "";
  events = [];
  cursor = lastStop = 0;
  pendingStop = null;
  clearInterval(poll);
  pause();
  for (const id of ["identity", "pads", "events", "summary", "detail", "stopState", "tick", "sync", "notice"])
    el(id).replaceChildren();
  for (const id of ["customer", "token", "reason"]) el(id).value = "";
  el("access").hidden = false;
  el("console").hidden = el("logout").hidden = true;
}

async function api(path, body) {
  const headers = {Authorization: "Bearer " + token};
  const options = {headers, cache: "no-store"};
  if (body) {
    headers["Content-Type"] = "application/json";
    options.method = "POST";
    options.body = JSON.stringify(body);
  }
  const response = await fetch("/api/" + path, options);
  const result = await response.json();
  if (!response.ok) throw Object.assign(new Error(result.error), {status: response.status});
  return result;
}

function run(action) {
  const current = session;
  el("notice").textContent = "";
  action(current).catch(error => {
    if (session !== current) return;
    if (error.status === 401) signOut();
    el("notice").textContent = error.message || "Unable to reach simulator";
  });
}

function describe(event) {
  const p = event.payload, m = p.mission_envelope;
  if (m) {
    const c = m.contract;
    return [m.drone_id, m.mission_id, c.flight_mode, percent(c.battery_state.soc) + " battery",
            m.coordinate_frame + " (" + c.position.map(n => n.toFixed(2)).join(", ") + ") m",
            m.timestamp + " s", m.data_validity].join(" · ");
  }
  return p.explanation || p.reason || ("ChargeNet · tick " + p.server_tick);
}

function select(index) {
  const event = events[index];
  el("track").value = index;
  el("summary").textContent = event ? describe(event) : "No recorded events in this view.";
  el("detail").textContent = event ? JSON.stringify(event, null, 2) : "";
  Array.from(el("events").children).forEach((node, i) =>
    node.setAttribute("aria-current", String(i === index)));
  if (event) el("events").scrollTop = Math.max(0, el("events").children[index].offsetTop -
      el("events").children[0].offsetTop - 64);
}

async function page(current, after) {
  const request = ++pageRequest;
  const query = new URLSearchParams({after_sequence: after, limit: 51});
  if (customer) query.set("customer_id", customer);
  const result = await api("replay?" + query);
  if (current !== session || request !== pageRequest) return;
  pause();
  cursor = after;
  events = result.events.slice(0, 50);
  el("next").disabled = result.events.length <= 50;
  el("start").disabled = !cursor;
  el("play").disabled = el("track").disabled = events.length < 2;
  el("track").max = Math.max(0, events.length - 1);
  el("events").replaceChildren(...events.map((event, index) => {
    const button = document.createElement("button");
    button.textContent = "#" + event.sequence + "   " + event.event_type + "   " + (event.customer_id || "");
    button.onclick = () => { pause(); select(index); };
    return button;
  }));
  select(0);
}

function charging(event) {
  el("pads").replaceChildren();
  if (!event) {
    el("tick").textContent = "Waiting for the first site snapshot.";
    return;
  }
  const p = event.payload;
  el("tick").textContent = "Last recorded tick " + p.server_tick + " · event #" + event.sequence;
  function line(title, detail, fault) {
    const row = document.createElement("div"), name = document.createElement("b");
    name.textContent = title;
    if (fault) name.className = "fault";
    row.append(name, document.createElement("br"), detail);
    el("pads").append(row);
  }
  for (const [pad, state] of Object.entries(p.pads)) {
    const r = p.requests.find(item => item.resource_id === pad);
    line(pad + " · " + state, r ? r.drone_id + " · " + percent(r.soc) + " at request" :
      "No assigned drone", state === "FAULT");
  }
  line(p.waiting_spot.id, p.waiting_spot.holder || "Vacant");
  line("Queue · " + p.queue_order.length, p.queue_order.join(" → ") || "Empty");
  for (const s of p.sessions)
    line(s.drone_id + " · " + s.job_id, percent(s.soc_on_return) + " → " + percent(s.soc_after_charge) +
      " · " + s.charge_energy_wh.toFixed(2) + " Wh · " + s.charge_duration_s.toFixed(1) + " s");
}

function showStop(event) {
  if ((event ? event.sequence : 0) < lastStop) return;
  if (event && event.sequence > lastStop) {
    pause();
    lastStop = event.sequence;
  }
  el("stopState").textContent = event ? "Stop requested · #" + event.sequence + " · " + event.payload.reason :
    "No stop request recorded.";
}

async function monitor(current) {
  if (!staff) return;
  const [site, stop] = await Promise.all([api("charging"), api("estop")]);
  if (current !== session) return;
  charging(site.event);
  showStop(stop.event);
  el("sync").textContent = "Checked " + new Date().toLocaleTimeString();
}

el("login").onsubmit = e => {
  e.preventDefault();
  session++;
  token = el("token").value.trim();
  el("token").value = "";
  run(async current => {
    const me = await api("me");
    if (current !== session) return;
    staff = ["operator", "admin"].includes(me.role);
    el("identity").textContent = me.principal_id + " · " + me.role;
    el("access").hidden = true;
    el("console").hidden = el("logout").hidden = false;
    el("stopPanel").hidden = el("chargePanel").hidden = el("filter").hidden = !staff;
    el("stop").disabled = false;
    el("title").textContent = staff ? "Operations" : "Your missions";
    if (staff) poll = setInterval(() => run(monitor), 5000);
    await Promise.all([page(current, 0), monitor(current)]);
  });
};
el("logout").onclick = signOut;
el("refresh").onclick = () => run(s => Promise.all([page(s, cursor), monitor(s)]));
el("start").onclick = () => run(s => page(s, 0));
el("next").onclick = () => run(s => page(s, events[events.length - 1].sequence));
el("filter").onsubmit = e => {
  e.preventDefault();
  customer = el("customer").value.trim();
  run(s => page(s, 0));
};
el("track").oninput = e => { pause(); select(Number(e.target.value)); };
el("play").onclick = () => {
  if (player) return pause();
  if (Number(el("track").value) === events.length - 1) select(0);
  el("play").textContent = "Pause";
  player = setInterval(() => {
    const next = Number(el("track").value) + 1;
    select(next);
    if (next >= events.length - 1) pause();
  }, 1000);
};
el("stopForm").onsubmit = e => {
  e.preventDefault();
  const reason = el("reason").value.trim();
  if (!reason) { el("notice").textContent = "Enter a reason for the stop."; return; }
  pause();
  if (!pendingStop || pendingStop.reason !== reason) pendingStop = {command_id: crypto.randomUUID(), reason};
  el("stop").disabled = true;
  run(async current => {
    try {
      const response = await api("estop", pendingStop);
      if (current !== session) return;
      showStop(response.event);
      pendingStop = null;
      el("reason").value = "";
      await page(current, cursor);
    } finally {
      if (current === session) el("stop").disabled = false;
    }
  });
};
