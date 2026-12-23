// SPDX-License-Identifier: Apache-2.0
// The interface of ImpactSim. The engine computes and draws; this page chooses the test, keeps the clock of the playback and
// asks for one picture at a time.
import { texts } from "./i18n.js";
import { LineChart } from "./chart.js";

const $ = id => document.getElementById(id);
const stored = key => { try { return localStorage.getItem(key); } catch { return null; } };
const store = (key, value) => { try { localStorage.setItem(key, value); } catch { /* private browsing */ } };

let language = stored("impactsim.language") || (navigator.language || "fr").slice(0, 2);
if (!texts[language]) language = "en";
const t = (key, values) => {
  let text = texts[language][key] ?? key;
  for (const [name, value] of Object.entries(values || {})) text = text.replace(`{${name}}`, value);
  return text;
};
const format = (value, digits = 0) => Number(value).toLocaleString(language, { minimumFractionDigits: digits, maximumFractionDigits: digits });

const call = (name, ...args) => webFront.cppFunction(name)(...args);
const view = $("view"), context = view.getContext("2d");

const state = {
  catalogue: null, status: null, results: null,
  test: { scenario: 0, vehicle: 1, solver: 2, speed: 50, overlap: 100, duration: 140, mesh: 100, driver: [true, true, true], passenger: [true, true, true],
    rearLeft: [false, true], rearRight: [false, true], dummies: { passenger: 0, rearLeft: 1, rearRight: 2 }, opponent: 1, opponentSpeed: 50,
    azimuth: 0, elevation: 0, opponentAzimuth: 0, opponentElevation: 0 },
  look: { mode: 7, yaw: 1.95, pitch: 0.22, distance: 11, pan: [0, 0, 0], edges: true, obstacle: true, occupants: true, floor: true, shadows: true, scale: 0, follow: false },
  time: 0, playing: true, rate: 0.02, loop: true, dirty: true, moving: 0, sharpness: 1, generation: 0, fringe: 0, drawn: false,
};
const seats = ["driver", "passenger", "rearLeft", "rearRight"];
const angles = ["azimuth", "elevation", "opponentAzimuth", "opponentElevation"];
const rates = [1, 0.5, 0.25, 0.1, 0.05, 0.02, 0.01, 0.005];
const cameras = { iso: [1.95, 0.22], side: [Math.PI / 2, 0.06], top: [Math.PI / 2, 1.5], front: [0.02, 0.1] };
const fringeModes = { 3: ["plasticStrain", 100], 4: ["stress", 1e-6], 5: ["deformation", 1000] };
const charts = [];
globalThis.impactsim = state;  // for the console

// ---------------------------------------------------------------------------------------------------------- building

const pictograms = {
  // Seen from above: the vehicle drives to the right.
  fullWidthFrontal: '<rect x="62" y="4" width="8" height="30" rx="1.500" fill="currentColor" stroke="none" opacity=".55"/>',
  offsetDeformable: '<rect x="62" y="4" width="8" height="17" rx="1.500" fill="currentColor" stroke="none" opacity=".55"/><rect x="56" y="4" width="6" height="17" rx="1" stroke-dasharray="2 2"/>',
  smallOverlap: '<rect x="62" y="4" width="8" height="10" rx="1.500" fill="currentColor" stroke="none" opacity=".55"/>',
  frontalPole: '<circle cx="64" cy="19" r="4" fill="currentColor" stroke="none" opacity=".55"/>',
  sidePole: '<circle cx="38" cy="5" r="4" fill="currentColor" stroke="none" opacity=".55"/>',
  vehicleToVehicle: '<rect x="50" y="10" width="22" height="18" rx="5" fill="currentColor" stroke="none" opacity=".55"/><path d="M73 19h-6M70 16l-3 3 3 3" stroke="var(--back)"/>',
  obliqueWall: '<rect x="62" y="0" width="8" height="38" rx="1.500" fill="currentColor" stroke="none" opacity=".55" transform="rotate(-18 66 19)"/>',
};
const car = '<rect x="16" y="10" width="42" height="18" rx="5"/><path d="M28 12.500v13M46 12.500v13M28 12.500h18M28 25.500h18" opacity=".5"/><path d="M4 19h8M9 16l3 3-3 3" stroke="var(--accent)"/>';
const leftCar = '<rect x="6" y="10" width="30" height="18" rx="5"/><path d="M14 12.500v13M27 12.500v13M14 12.500h13M14 25.500h13" opacity=".5"/><path d="M38 19h8M43 16l3 3-3 3" stroke="var(--accent)"/>';
const sideCar = '<rect x="27" y="10" width="20" height="26" rx="5"/><path d="M37 46v-6M34 43l3-3 3 3" stroke="var(--accent)" transform="translate(0 -4)"/>';

function choice(container, count, selected, render, pick) {
  container.replaceChildren();
  for (let i = 0; i < count; ++i) {
    const button = document.createElement("button");
    button.type = "button";
    button.setAttribute("role", "radio");
    button.setAttribute("aria-checked", String(i === selected()));
    render(button, i);
    button.addEventListener("click", () => {
      pick(i);
      for (const [index, other] of [...container.children].entries()) other.setAttribute("aria-checked", String(index === selected()));
    });
    container.append(button);
  }
}

function build() {
  const c = state.catalogue, test = state.test, look = state.look;
  document.documentElement.lang = language;
  $("toggle-language").textContent = language === "fr" ? "EN" : "FR";
  for (const element of document.querySelectorAll("[data-t]")) element.textContent = t(element.dataset.t);
  for (const element of document.querySelectorAll("[data-tip]")) element.setAttribute("aria-label", t(element.dataset.tip));

  choice($("scenarios"), c.scenarios.length, () => test.scenario, (button, i) => {
    const name = c.scenarios[i].name;
    button.className = "card";
    button.innerHTML = `<svg viewBox="0 0 74 38">${name === "sidePole" ? sideCar : name === "vehicleToVehicle" ? leftCar : car}${pictograms[name] || ""}</svg><b></b><small></small>`;
    button.querySelector("b").textContent = t("scenario." + name);
    button.querySelector("small").textContent = `${format(c.scenarios[i].speed)} km/h`;
  }, i => {
    test.scenario = i;
    test.speed = Math.round(c.scenarios[i].speed);
    test.overlap = Math.round(c.scenarios[i].overlap * 20) * 5;
    test.duration = Math.round(c.scenarios[i].duration * 100) * 10;
    test.opponentSpeed = Math.round(c.scenarios[i].opponentSpeed);
    sliders();
  });
  choice($("vehicles"), c.vehicles.length, () => test.vehicle, (button, i) => { button.textContent = t("vehicle." + c.vehicles[i].name); }, i => { test.vehicle = i; vehicleHint(); });
  choice($("opponents"), c.vehicles.length, () => test.opponent, (button, i) => { button.textContent = t("vehicle." + c.vehicles[i].name); }, i => { test.opponent = i; vehicleHint(); });
  choice($("solvers"), c.solvers.length, () => test.solver, (button, i) => {
    button.innerHTML = "<b></b><small></small>";
    button.querySelector("b").textContent = t("solver." + c.solvers[i]);
    button.querySelector("small").textContent = t(`solver.${c.solvers[i]}.note`);
  }, i => { test.solver = i; });
  choice($("modes"), c.views.length, () => look.mode, (button, i) => { button.textContent = t("view." + c.views[i]); button.title = String(i + 1); }, i => { look.mode = i; changed(); legend(); });

  $("cameras").replaceChildren(...Object.keys(cameras).map(name => {
    const button = document.createElement("button");
    button.className = "icon label";
    button.textContent = t("camera." + name);
    button.addEventListener("click", () => { [look.yaw, look.pitch] = cameras[name]; look.pan = [0, 0, 0]; look.distance = name === "top" ? 14 : 11; changed(); });
    return button;
  }), toggle("follow", "camera.follow"));
  $("toggles").replaceChildren(...["edges", "obstacle", "occupants", "floor", "shadows"].map(name => toggle(name, "toggle." + name)));
  $("scale").replaceChildren(...["Rainbow", "Viridis", "Cool-warm", "Inferno"].map((name, i) => new Option(name, i, false, i === look.scale)));
  for (const seat of seats.slice(1)) {
    const select = $(`${seat}-dummy`);
    select.setAttribute("aria-label", `${t("setup.dummy")}, ${t("seat." + seat)}`);
    select.replaceChildren(...state.catalogue.dummies.map((name, i) => { const option = new Option(t("dummy." + name), i, false, i === state.test.dummies[seat]); option.title = t(`dummy.${name}.note`); return option; }));
  }
  $("rate").replaceChildren(...rates.map(rate => new Option(rate === 1 ? t("time.real") : `1/${Math.round(1 / rate)}`, rate, false, rate === state.rate)));
  sliders();
  vehicleHint();
  buildCharts();
  legend();
  refresh();
  clock();
}

function toggle(name, label) {
  const button = document.createElement("button");
  button.className = "icon label";
  button.textContent = t(label);
  button.setAttribute("aria-pressed", String(state.look[name]));
  button.addEventListener("click", () => { state.look[name] = !state.look[name]; button.setAttribute("aria-pressed", String(state.look[name])); changed(); });
  return button;
}

function sliders() {
  const test = state.test;
  $("opponent-section").hidden = state.catalogue.scenarios[test.scenario].name !== "vehicleToVehicle";
  for (const [id, unit] of [["speed", "km/h"], ["overlap", "%"], ["duration", "ms"], ["mesh", "mm"], ["opponentSpeed", "km/h"], ...angles.map(id => [id, "°"])]) {
    $(id).value = test[id];
    $(id + "-out").textContent = `${format(test[id])} ${unit}`;
  }
  for (const seat of seats) {
    for (const [i, part] of ["present", "belt", "airbag"].entries()) if ($(`${seat}-${part}`)) $(`${seat}-${part}`).checked = test[seat][i];
    document.querySelector(`.occupant[data-seat="${seat}"]`).classList.toggle("off", !test[seat][0]);
    if (seat !== "driver") $(`${seat}-dummy`).value = test.dummies[seat];
  }
}
function vehicleHint() {
  const v = state.catalogue.vehicles[state.test.vehicle];
  $("vehicle-hint").textContent = `${format(v.length, 2)} × ${format(v.width, 2)} × ${format(v.height, 2)} m · ${format(v.mass)} kg`;
  const o = state.catalogue.vehicles[state.test.opponent];
  $("opponent-hint").textContent = `${format(o.length, 2)} × ${format(o.width, 2)} × ${format(o.height, 2)} m · ${format(o.mass)} kg`;
}

const twoVehicles = () => Boolean(state.status && state.status.scenario && state.catalogue.scenarios[state.status.scenario[0]].name === "vehicleToVehicle");

function buildCharts() {
  charts.length = 0;
  const two = state.chartsForTwo = twoVehicles();
  const add = (container, key, series) => {
    const box = document.createElement("div");
    box.className = "chart";
    box.innerHTML = `<header><b></b><small></small><div class="keys"></div></header><canvas></canvas>`;
    box.querySelector("b").textContent = t(`chart.${key}`);
    box.querySelector("small").textContent = t(`chart.${key}.note`);
    if (series.length > 1)
      for (const [i, s] of series.entries()) {
        const entry = document.createElement("span"), mark = document.createElement("i");
        mark.style.background = `var(--series-${i + 1})`;
        entry.append(mark, t("series." + s.label));
        box.querySelector(".keys").append(entry);
      }
    container.append(box);
    const chart = new LineChart(box.querySelector("canvas"), series.map(s => ({ ...s, name: s.label ? t("series." + s.label) : t(`chart.${key}`) })), {
      format, tooltip: $("tooltip"), seek: seconds => seek(seconds), unit: t(`chart.${key}.note`).split(",")[0],
    });
    charts.push(chart);
    return chart;
  };
  const structure = $("charts-structure"), energy = $("charts-energy");
  structure.replaceChildren();
  energy.replaceChildren();
  const from = key => r => [r[key], r.period];
  const theirs = key => r => [r[key] || [], r.period];
  add(structure, "acceleration", two ? [{ label: "vehicle", values: r => [r.acceleration.map(v => -v), r.period] }, { label: "opponent", values: theirs("opponentAcceleration") }]
    : [{ values: r => [r.acceleration.map(v => -v), r.period] }]);
  add(structure, "velocity", two ? [{ label: "vehicle", values: from("velocity") }, { label: "opponent", values: theirs("opponentVelocity") }] : [{ values: from("velocity") }]);
  add(structure, "force", [{ values: r => [r.barrierForce.map(Math.abs), r.period] }]);
  add(structure, "displacement", [{ values: from("displacement") }]);
  add(energy, "energy", [{ label: "kinetic", values: from("kineticEnergy") }, { label: "internal", values: from("internalEnergy") },
    { label: "dissipated", values: from("dissipatedEnergy") }, { label: "total", values: from("totalEnergy") }]);
  state.occupantsKey = "";
}

// ------------------------------------------------------------------------------------------------------------ results

function refresh() {
  const s = state.status;
  if (!s || s.generation === undefined) return;
  const chip = $("state-chip");
  chip.dataset.state = s.state;
  $("state-text").textContent = s.state === "running" ? `${t("state.running")} ${format(s.progress * 100)} %` : t("state." + s.state);
  $("state-meter").style.width = `${Math.round(s.progress * 100)}%`;
  const c = state.catalogue, sc = s.scenario;
  if (twoVehicles() !== state.chartsForTwo) buildCharts();
  const against = twoVehicles() ? ` ${t("against")} ${t("vehicle." + c.vehicles[sc[13]].name)} · ${format(sc[14])} km/h` : "";
  $("headline").textContent = `${t("scenario." + c.scenarios[sc[0]].name)} · ${t("vehicle." + c.vehicles[sc[1]].name)} · ${format(sc[3])} km/h${against} · ${t("solver." + c.solvers[sc[2]])}`;
  $("time").max = sc[5] * 1000;
  const m = s.summary;
  const tiles = [["peak", m.peakDeceleration, 1, "g"], ["crush", m.dynamicCrush * 1000, 0, "mm"], ["deltaV", m.velocityChange * 3.6, 1, "km/h"],
    ["force", m.peakBarrierForce / 1000, 0, "kN"], ["stop", m.timeOfZeroVelocity * 1000, 0, "ms"], ["balance", m.energyError * 100, 1, "%"]];
  if (twoVehicles())
    tiles.push(["opponentPeak", m.opponentPeakDeceleration, 1, "g"], ["opponentCrush", m.opponentCrush * 1000, 0, "mm"], ["opponentDeltaV", m.opponentVelocityChange * 3.6, 1, "km/h"]);
  $("tiles").replaceChildren(...tiles.map(([key, value, digits, unit]) => {
    const tile = document.createElement("div");
    tile.className = "tile";
    tile.innerHTML = "<span></span><b></b><i></i>";
    tile.children[0].textContent = t("tile." + key);
    tile.children[1].textContent = value > 0 || key === "balance" ? format(value, digits) : "–";
    tile.children[2].textContent = unit;
    return tile;
  }));
  const broken = (s.glazing || []).map(([name, ms]) => {
    const theirs = name.startsWith("opponent."), pane = theirs ? name.slice(9) : name;
    return `${t("pane." + pane)}${theirs ? ` (${t("series.opponent").toLowerCase()})` : ""} ${t(pane === "windscreen" ? "glazing.cracked" : "glazing.shattered")} ${format(ms)} ms`;
  });
  $("glazing-facts").textContent = `${t("glazing")} : ${broken.length ? broken.join(" · ") : t("glazing.intact")}`.replace(" :", language === "fr" ? " :" : ":");
  $("run-facts").textContent = s.nodes ? t("facts", { nodes: format(s.nodes), triangles: format(s.triangles), links: format(s.links), step: format(m.timeStep * 1e6, 1),
    steps: format(m.steps), wall: format(m.wallTime, 1), mass: format(m.redistributedMass * 100, 1) }) : "";
  const veil = $("veil");
  if (s.rendererError) {
    veil.className = "veil error";
    $("veil-text").textContent = `${t("veil.norenderer")} ${s.rendererError}`;
  } else {
    veil.className = state.drawn ? "veil gone" : "veil";
    $("veil-text").textContent = t("veil.computing");
  }
  const r = state.results;
  if (r && r.generation === s.generation) {
    for (const chart of charts) chart.data(r, sc[5]);
    occupants(r);
    pulse();
  }
}

/// What holds a dummy: a belt, or the harness of a child seat, and a frontal airbag in front.
function restraintOf(o) {
  const held = o.dummy === "child3" ? "harness" : "belt";
  return t("restraint." + (o.belted ? (o.hasAirbag ? held + "Both" : held) : o.hasAirbag ? "airbag" : "none"));
}
function occupants(r) {
  const host = $("occupant-cards");
  const key = `${r.generation}:${r.occupants.map(o => o.seat + o.dummy).join()}:${language}`;
  if (state.occupantsKey !== key) {
    state.occupantsKey = key;
    charts.splice(5);
    host.replaceChildren();
    if (!r.occupants.length) host.textContent = t("occupants.none");
    for (const [index, o] of r.occupants.entries()) {
      const card = document.createElement("div");
      card.className = "dummy";
      card.innerHTML = `<header><div><b></b><small></small></div><div class="risk"><b></b><small></small></div></header><div class="criteria"></div>`;
      card.querySelector("b").textContent = o.dummy === "adult" ? t("seat." + o.seat) : `${t("seat." + o.seat)} · ${t("dummy." + o.dummy)}`;
      card.querySelector("small").textContent = restraintOf(o);
      card.querySelector(".risk small").textContent = t("risk");
      host.append(card);
      for (const [name, series] of [["head", ["head", "chest"]], ["belt", ["belt", "femurLeft", "femurRight"]], ...(o.hasAirbag ? [["airbag", ["airbag"]]] : [])]) {
        const box = document.createElement("div");
        box.className = "chart";
        box.innerHTML = `<header><b></b><small></small><div class="keys"></div></header><canvas></canvas>`;
        box.querySelector("b").textContent = t(`chart.${name}`);
        box.querySelector("small").textContent = t(`chart.${name}.note`);
        for (const [i, label] of series.length > 1 ? series.entries() : []) {
          const entry = document.createElement("span"), mark = document.createElement("i");
          mark.style.background = `var(--series-${i + 1})`;
          entry.append(mark, t("series." + label));
          box.querySelector(".keys").append(entry);
        }
        card.append(box);
        charts.push(new LineChart(box.querySelector("canvas"), series.map(label => ({ name: t("series." + label), values: results => {
          const occupant = results.occupants[index];
          return occupant ? [occupant[label], occupant.period] : [[], 1];
        } })), { format, tooltip: $("tooltip"), seek: seconds => seek(seconds), unit: t(`chart.${name}.note`).split(",")[0] }));
      }
    }
    for (const chart of charts.slice(5)) chart.data(r, state.status.scenario[5]);
  }
  for (const [index, o] of r.occupants.entries()) {
    const card = host.children[index], j = o.injuries, limits = o.limits ?? state.catalogue.limits;
    if (!card) continue;
    card.querySelector(".risk b").textContent = `${format(j.combinedRisk * 100)} %`;
    const restraint = restraintOf(o);
    card.querySelector("header small").textContent = j.ejection > 0.005
      ? `${restraint} · ${t(j.ejection > 0.995 ? "ejection.complete" : "ejection.partial")} (${format(j.ejection * 100)} %)` : restraint;
    const rows = [["hic", j.hic15, limits.hic15, 0, ""], ["chest", j.chestClip, limits.chestClip, 1, "g"], ["deflection", j.chestDeflection, limits.chestDeflection, 0, "mm"],
      ...(limits.femur > 0 ? [["femur", Math.max(j.femurLeft, j.femurRight), limits.femur, 1, "kN"]] : []), ["neck", j.neckInjury, limits.neckInjury, 2, ""]];
    card.querySelector(".criteria").replaceChildren(...rows.map(([name, value, limit, digits, unit]) => {
      const row = document.createElement("div"), ratio = value / limit, level = ratio > 1 ? "critical" : ratio > 0.8 ? "warning" : "good";
      row.className = "criterion";
      row.dataset.level = level;
      row.innerHTML = `<span></span><span class="value"></span><div class="gauge"><i></i></div><span class="verdict"></span>`;
      row.children[0].textContent = t("criterion." + name);
      row.children[1].textContent = `${format(value, digits)} ${unit}`;
      const small = document.createElement("small");
      small.textContent = ` / ${format(limit, digits)} ${t("limit")}`;
      row.children[1].append(small);
      row.querySelector("i").style.width = `${Math.min(100, ratio / 1.5 * 100)}%`;
      row.children[3].textContent = t("level." + level);
      return row;
    }));
  }
}

/// The deceleration pulse behind the time cursor, and how far the computation went.
function pulse() {
  const canvas = $("pulse"), s = state.status, r = state.results;
  if (!s || s.generation === undefined) return;
  const ratio = Math.min(devicePixelRatio || 1, 2), w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * ratio)) { canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio); }
  const g = canvas.getContext("2d"), style = getComputedStyle(document.documentElement);
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, w, h);
  const duration = s.scenario[5], done = Math.min(1, s.computed / duration);
  g.fillStyle = style.getPropertyValue("--field");
  g.beginPath(); g.roundRect(0, 0, w, h, 8); g.fill();
  g.fillStyle = style.getPropertyValue("--field-hover");
  g.beginPath(); g.roundRect(0, 0, w * done, h, 8); g.fill();
  if (r && r.generation === s.generation && r.acceleration.length > 1) {
    const peak = Math.max(1, ...r.acceleration.map(v => -v));
    g.beginPath();
    g.moveTo(0, h);
    r.acceleration.forEach((v, i) => g.lineTo(i * r.period / duration * w, h - 3 - Math.max(0, -v) / peak * (h - 10)));
    g.lineTo((r.acceleration.length - 1) * r.period / duration * w, h);
    g.closePath();
    g.globalAlpha = 0.5;
    g.fillStyle = style.getPropertyValue("--accent");
    g.fill();
    g.globalAlpha = 1;
  }
  g.fillStyle = style.getPropertyValue("--ink-3");
  g.font = "10px system-ui";
  for (let ms = 20; ms < duration * 1000; ms += 20) {
    const x = ms / 1000 / duration * w;
    g.fillRect(x, h - 4, 1, 4);
    if (w / (duration * 50) > 34 || ms % 40 === 0) g.fillText(String(ms), x + 3, 11);
  }
}

function legend() {
  const fringe = fringeModes[state.look.mode], box = $("legend");
  box.hidden = !fringe;
  if (!fringe || !state.catalogue) return;
  $("legend-title").textContent = t("legend." + fringe[0]);
  const stops = state.catalogue.scales[state.look.scale], g = $("legend-ramp").getContext("2d"), bands = 12;
  for (let band = 0; band < bands; ++band) {
    const position = (band + 0.5) / bands * (stops.length - 1), i = Math.min(stops.length - 2, Math.floor(position)), f = position - i;
    g.fillStyle = `rgb(${stops[i].map((v, k) => Math.round(v + (stops[i + 1][k] - v) * f)).join()})`;
    g.fillRect(0, 200 - (band + 1) * 200 / bands, 16, 200 / bands + 1);
  }
  const top = state.fringe * fringe[1], digits = top >= 100 ? 0 : 1;
  $("legend-ticks").replaceChildren(...[1, 0.75, 0.5, 0.25, 0].map(f => { const tick = document.createElement("span"); tick.textContent = format(top * f, f ? digits : 0); return tick; }));
}

// ------------------------------------------------------------------------------------------------------------ playing

function changed() { state.dirty = true; state.moving = performance.now(); }
function seek(seconds, keepPlaying = false) {
  const s = state.status, limit = s && s.computed !== undefined ? s.computed : 0;
  state.time = Math.max(0, Math.min(seconds, limit));
  if (!keepPlaying) setPlaying(false);
  state.dirty = true;
  clock();
}
function setPlaying(on) {
  state.playing = on;
  $("play-shape").setAttribute("d", on ? "M7 5h3.500v14H7zM13.500 5H17v14h-3.500z" : "M7 4.500v15l12-7.500z");
}
function clock() {
  $("time").value = state.time * 1000;
  $("clock").innerHTML = `${format(state.time * 1000, 1)}<small>ms</small>`;
  for (const chart of charts) chart.cursor(state.time);
}

async function paint() {
  let last = performance.now();
  for (;;) {
    const now = performance.now(), elapsed = (now - last) / 1000, s = state.status;
    last = now;
    if (state.playing && s && s.computed !== undefined) {
      const end = s.computed, finished = s.state !== "running";
      let next = state.time + elapsed * state.rate;
      if (next >= end) {
        // While the computation runs, the playback waits for it at its edge.
        if (!finished) next = end;
        else if (state.loop && end > 0) next = state.time >= end ? 0 : end;
        else { next = end; setPlaying(false); }
      }
      if (next !== state.time) { state.time = next; state.dirty = true; clock(); }
    }
    const interacting = state.playing || now - state.moving < 250;
    const sharp = interacting ? state.sharpness : 1;
    if (!state.dirty && state.shown === sharp) { await new Promise(requestAnimationFrame); continue; }
    state.dirty = false;
    const ratio = Math.min(devicePixelRatio || 1, 2) * sharp;
    const scale = Math.min(1, 1920 / (view.clientWidth * ratio));
    const width = Math.max(160, Math.round(view.clientWidth * ratio * scale)), height = Math.max(120, Math.round(view.clientHeight * ratio * scale));
    const l = state.look, started = performance.now();
    try {
      const [w, h, , fringe, bytes] = await call("view.render", [l.mode, l.yaw, l.pitch, l.distance, ...l.pan, width, height, state.time, +l.edges, +l.obstacle, +l.occupants,
        +l.floor, +l.shadows, l.scale, 12, 0, interacting ? 78 : 90, +l.follow,
        // A narrow window keeps the width of the scene: the angle opens upwards.
        Math.min(1.3, 2 * Math.atan(Math.tan(0.28) * Math.max(1, 1.5 * height / width)))]);
      if (bytes.length) {
        const bitmap = await createImageBitmap(new Blob([bytes], { type: "image/jpeg" }));
        if (view.width !== w || view.height !== h) { view.width = w; view.height = h; }
        context.drawImage(bitmap, 0, 0);
        bitmap.close();
        state.shown = sharp;
        if (!state.drawn) { state.drawn = true; refresh(); }
        if (fringe !== state.fringe) { state.fringe = fringe; legend(); }
      } else await new Promise(resolve => setTimeout(resolve, 120));
      // Pictures follow the hand: fewer pixels when they take too long, all of them when there is time.
      const spent = performance.now() - started;
      if (interacting) state.sharpness = Math.max(0.5, Math.min(1, state.sharpness * (spent > 90 ? 0.88 : spent < 45 ? 1.1 : 1)));
      state.spent = spent;
    } catch (error) {
      console.warn(error);
      await new Promise(resolve => setTimeout(resolve, 500));
      state.dirty = true;
    }
  }
}

async function watch() {
  let seen = -1, asked = 0;
  for (;;) {
    try {
      const s = JSON.parse(await call("sim.status"));
      const fresh = s.generation !== state.generation;
      state.status = s;
      if (fresh) {
        state.generation = s.generation;
        state.results = null;
        seen = -1;
        state.time = 0;
        setPlaying(true);
        Object.assign(state.test, { scenario: s.scenario[0], vehicle: s.scenario[1], solver: s.scenario[2], speed: Math.round(s.scenario[3]), overlap: Math.round(s.scenario[4] * 100),
          duration: Math.round(s.scenario[5] * 1000), mesh: Math.round(s.scenario[6] * 1000), driver: s.scenario.slice(7, 10).map(Boolean), passenger: s.scenario.slice(10, 13).map(Boolean),
          opponent: s.scenario[13] ?? 1, opponentSpeed: Math.round(s.scenario[14] ?? 50), rearLeft: s.scenario.slice(16, 18).map(Boolean), rearRight: s.scenario.slice(19, 21).map(Boolean),
          dummies: { passenger: s.scenario[15] ?? 0, rearLeft: s.scenario[18] ?? 1, rearRight: s.scenario[21] ?? 2 },
          azimuth: s.scenario[22] ?? 0, elevation: s.scenario[23] ?? 0, opponentAzimuth: s.scenario[24] ?? 0, opponentElevation: s.scenario[25] ?? 0 });
        build();
      }
      const now = performance.now();
      if (s.frames !== seen && (now - asked > 400 || s.state !== "running")) {
        seen = s.frames;
        asked = now;
        state.results = JSON.parse(await call("sim.results"));
        state.dirty = true;
      }
      refresh();
    } catch (error) {
      console.warn(error);
    }
    await new Promise(resolve => setTimeout(resolve, state.status && state.status.state === "running" ? 200 : 900));
  }
}

function run() {
  const x = state.test;
  call("sim.run", [x.scenario, x.vehicle, x.solver, x.speed, x.overlap / 100, x.duration / 1000, x.mesh / 1000, ...x.driver.map(Number), ...x.passenger.map(Number), x.opponent, x.opponentSpeed,
    x.dummies.passenger, ...x.rearLeft.map(Number), x.dummies.rearLeft, ...x.rearRight.map(Number), x.dummies.rearRight, ...angles.map(id => x[id])]);
  if (matchMedia("(max-width: 900px)").matches) panel("setup", false);
}

// -------------------------------------------------------------------------------------------------------------- input

function panel(name, open) {
  const element = $(name), button = $("toggle-" + name);
  const show = open ?? element.classList.contains("closed");
  element.classList.toggle("closed", !show);
  button.setAttribute("aria-pressed", String(show));
  document.body.classList.toggle(name + "-closed", !show);
  if (show && matchMedia("(max-width: 900px)").matches) panel(name === "setup" ? "results" : "setup", false);
}

function wire() {
  for (const id of ["speed", "overlap", "duration", "mesh", "opponentSpeed", ...angles]) $(id).addEventListener("input", event => { state.test[id] = Number(event.target.value); sliders(); });
  for (const seat of seats) {
    for (const [i, part] of ["present", "belt", "airbag"].entries())
      $(`${seat}-${part}`)?.addEventListener("change", event => { state.test[seat][i] = event.target.checked; sliders(); });
    $(`${seat}-dummy`)?.addEventListener("change", event => { state.test.dummies[seat] = +event.target.value; });
  }
  $("run").addEventListener("click", run);
  $("scale").addEventListener("change", event => { state.look.scale = Number(event.target.value); changed(); legend(); });
  $("rate").addEventListener("change", event => { state.rate = Number(event.target.value); });
  $("time").addEventListener("input", event => seek(Number(event.target.value) / 1000));
  $("play").addEventListener("click", () => {
    const s = state.status;
    if (!state.playing && s && s.state !== "running" && state.time >= s.computed) state.time = 0;
    setPlaying(!state.playing);
  });
  $("to-start").addEventListener("click", () => seek(0));
  $("step-back").addEventListener("click", () => seek(state.time - 0.001));
  $("step-forward").addEventListener("click", () => seek(state.time + 0.001));
  $("loop").addEventListener("click", event => { state.loop = !state.loop; event.currentTarget.setAttribute("aria-pressed", String(state.loop)); });
  $("toggle-setup").addEventListener("click", () => panel("setup"));
  $("toggle-results").addEventListener("click", () => panel("results"));
  $("toggle-language").addEventListener("click", () => { language = language === "fr" ? "en" : "fr"; store("impactsim.language", language); build(); });
  $("toggle-theme").addEventListener("click", () => {
    const root = document.documentElement, next = root.dataset.theme === "light" ? "dark" : "light";
    root.dataset.theme = next;
    store("impactsim.theme", next);
    for (const chart of charts) chart.draw();
    pulse();
  });
  $("toggle-fullscreen").addEventListener("click", () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen?.());
  for (const tab of document.querySelectorAll('[role="tab"]'))
    tab.addEventListener("click", () => {
      for (const other of document.querySelectorAll('[role="tab"]')) other.setAttribute("aria-selected", String(other === tab));
      for (const page of document.querySelectorAll(".tabpage")) page.hidden = page.dataset.page !== tab.dataset.tab;
      for (const chart of charts) chart.draw();
    });

  // The camera: drag to turn, shift or the right button to move, wheel or pinch to come closer.
  const pointers = new Map();
  let pinch = 0;
  const pan = (dx, dy) => {
    const l = state.look, k = l.distance * 0.0016;
    l.pan[0] += (Math.sin(l.yaw) * dx - Math.sin(l.pitch) * Math.cos(l.yaw) * dy) * k;
    l.pan[1] += (-Math.cos(l.yaw) * dx - Math.sin(l.pitch) * Math.sin(l.yaw) * dy) * k;
    l.pan[2] += Math.cos(l.pitch) * dy * k;
  };
  view.addEventListener("pointerdown", event => {
    view.setPointerCapture(event.pointerId);
    pointers.set(event.pointerId, event);
    view.classList.add("dragging");
    pinch = 0;
  });
  view.addEventListener("pointermove", event => {
    const before = pointers.get(event.pointerId);
    if (!before) return;
    const dx = event.clientX - before.clientX, dy = event.clientY - before.clientY, l = state.look;
    pointers.set(event.pointerId, event);
    if (pointers.size === 2) {
      const [a, b] = [...pointers.values()], gap = Math.hypot(a.clientX - b.clientX, a.clientY - b.clientY);
      if (pinch) l.distance = Math.max(1.5, Math.min(40, l.distance * pinch / gap));
      pinch = gap;
      pan(dx / 2, dy / 2);
    } else if (event.shiftKey || before.buttons === 2 || before.buttons === 4) pan(dx, dy);
    else {
      l.yaw -= dx * 0.006;
      l.pitch = Math.max(-0.04, Math.min(1.54, l.pitch + dy * 0.005));
    }
    changed();
  });
  const release = event => { pointers.delete(event.pointerId); pinch = 0; if (!pointers.size) view.classList.remove("dragging"); };
  view.addEventListener("pointerup", release);
  view.addEventListener("pointercancel", release);
  view.addEventListener("contextmenu", event => event.preventDefault());
  view.addEventListener("wheel", event => {
    event.preventDefault();
    state.look.distance = Math.max(1.5, Math.min(40, state.look.distance * Math.exp(event.deltaY * 0.0012)));
    changed();
  }, { passive: false });
  view.addEventListener("dblclick", () => { state.look.pan = [0, 0, 0]; changed(); });

  addEventListener("keydown", event => {
    if (event.target.matches("input, select, textarea") && event.key !== " ") return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    const s = state.status, end = s && s.computed !== undefined ? s.computed : 0;
    if (event.key === " ") { if (event.target.matches("button")) return; $("play").click(); }
    else if (event.key === "ArrowLeft") seek(state.time - (event.shiftKey ? 0.01 : 0.001));
    else if (event.key === "ArrowRight") seek(state.time + (event.shiftKey ? 0.01 : 0.001));
    else if (event.key === "Home") seek(0);
    else if (event.key === "End") seek(end);
    else if (event.key >= "1" && event.key <= "8") $("modes").children[Number(event.key) - 1]?.click();
    else if (event.key === "f") $("toggle-fullscreen").click();
    else return;
    event.preventDefault();
  });
  new ResizeObserver(() => { changed(); pulse(); for (const chart of charts) chart.draw(); }).observe(document.body);

  // Names of the buttons that only show a pictogram.
  const tip = $("tooltip");
  addEventListener("pointerover", event => {
    const target = event.target.closest?.("[data-tip]");
    if (!target || event.pointerType === "touch") return;
    tip.textContent = t(target.dataset.tip);
    tip.hidden = false;
    const box = target.getBoundingClientRect(), below = box.top < 80;
    tip.style.left = `${Math.max(8, Math.min(innerWidth - tip.offsetWidth - 8, box.left + box.width / 2 - tip.offsetWidth / 2))}px`;
    tip.style.top = `${below ? box.bottom + 8 : box.top - tip.offsetHeight - 8}px`;
  });
  addEventListener("pointerout", event => { if (event.target.closest?.("[data-tip]")) tip.hidden = true; });
}

// --------------------------------------------------------------------------------------------------------------- start

const theme = stored("impactsim.theme");
if (theme) document.documentElement.dataset.theme = theme;
$("veil-text").textContent = t("veil.connecting");
wire();
const narrow = matchMedia("(max-width: 900px)");
const fold = () => { if (narrow.matches) { panel("setup", false); panel("results", false); } };
narrow.addEventListener("change", fold);
fold();
await webFront.ready;
state.catalogue = JSON.parse(await call("sim.catalogue"));
build();
clock();
watch();
paint();
