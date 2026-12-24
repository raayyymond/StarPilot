// Recording review page: talks to the server (CONTRACT.md), keeps the cursor, draws the three panes and the side column.
// The address bar holds the state (recording, time, hidden / shown layers, tracker run), so a link shows the same thing.
"use strict";

const $ = (id) => document.getElementById(id);
const SPEEDS = [0.25, 0.5, 1, 2, 4];
const CHUNK = 20;                                  // moments per request
const CAMS = ["front", "rear"];
const DEFAULT_STRIPS = ["speed", "zone", "lead_diff"];
const ZOOMS = [1, 1.5, 2, 3];                      // top view: how much further out
const params = new URLSearchParams(location.search);
const FORCE_SLOW = params.get("slow") === "1";

const S = {
  recordings: [], rec: null, idx: null, gen: 0,
  i: 0, playing: false, speed: 1, playT: 0, last: 0,
  layers: new Set(), run: null,
  chunks: new Map(),                               // first moment -> answer list, or null while loading
  singles: new Map(), wanted: [], asking: false,   // the moment under the cursor is asked alone; chunks in order of need
  settle: 0, next: 0,                              // slow picture mode: the picture being fetched while playing
  cams: {}, selected: null, range: [null, null], strips: new Set(), stripData: new Map(),
  job: null, hover: "front", lastExport: null, raw: false, setup: null, zoom: 1,
};

const panes = {};
for (const [name, id] of [["front", "paneFront"], ["rear", "paneRear"], ["top", "paneTop"]]) {
  const el = $(id);
  panes[name] = { name, el, canvas: el.querySelector("canvas"), shown: null, size: name === "top" ? [497, 1080] : [960, 540] };
}

const timeline = new Timeline($("timeline"), {
  onSeek: (t) => { pause(); seek(momentAt(t)); },
  onHover: (text, x, y) => tip(text, x, y),
});

// ------------------------------------------------------------------ server
async function api(url, body) {
  const opt = body === undefined ? undefined : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  let r;
  try { r = await fetch(url, opt); } catch { throw new Error("the review server does not answer"); }
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || `${r.status} ${r.statusText}`);
  return j;
}
const recUrl = (tail) => `/api/rec/${encodeURIComponent(S.rec)}/${tail}`;
const status = (text) => { $("status").textContent = text || ""; };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// follow a server job; resolves with its result, null if cancelled
async function runJob(id, what) {
  S.job = id;
  $("job").hidden = false;
  try {
    for (;;) {
      const j = await api(`/api/job/${id}`);
      $("jobBar").value = j.total ? j.done * 1000 / j.total : 0;
      $("jobText").textContent = `${what}: ${j.message || j.state}`;
      if (j.state === "done") return j.result || {};
      if (j.state === "error") throw new Error(j.error || `${what} failed`);
      if (j.state === "cancelled") return null;
      await sleep(250);
    }
  } finally {
    if (S.job === id) { S.job = null; $("job").hidden = true; }
  }
}

// ------------------------------------------------------------------ recordings
function fillRecordings(answer) {
  S.recordings = answer.recordings;
  const sel = $("recSel");
  sel.replaceChildren(new Option(answer.recordings.length ? "choose..." : "no recording found: use Add folder", ""));
  for (const r of answer.recordings) {
    const o = new Option(r.label, r.id);
    o.title = r.path;
    sel.append(o);
  }
  sel.value = S.rec || "";
}

async function openRecording(id, state = {}) {
  const gen = ++S.gen;
  pause();
  status("");
  try {
    $("recSel").value = id;
    const { job } = await api("/api/open", { id });
    const result = await runJob(job, "opening");
    if (!result || gen !== S.gen) return;
    S.rec = result.rec || id;
    const idx = await api(recUrl("index"));
    if (gen !== S.gen) return;
    useIndex(idx, state);
  } catch (e) {
    console.warn(e.stack || e.message);
    status(e.message);
  }
}

function useIndex(idx, state) {
  S.idx = idx;
  for (const cam of CAMS) {
    S.cams[cam]?.close();
    const c = idx.cameras[cam];
    S.cams[cam] = c && new CameraSource({ rec: S.rec, cam, pictures: c.pictures, codec: idx.codec, slow: FORCE_SLOW, onPicture: redraw,
      onSlow: () => { status("Slow picture mode: this browser cannot decode the video itself (use Google Chrome with Settings > System > graphics acceleration on)"); setTimeout(() => S.idx && request()); } });
    panes[cam].el.querySelector(".title").textContent = `${cam.toUpperCase()} camera`;
  }
  for (const name in panes) {
    panes[name].size = idx.panes[name] || panes[name].size;
    panes[name].shown = null;
  }
  S.layers = new Set(state.layers ? state.layers.split(",").filter(Boolean) : idx.layers.filter((l) => l.default).map((l) => l.name));
  // nothing for the usual settings: the newest run there is (its name says what it was computed with)
  S.run = idx.runs.some((r) => r.key === state.run) ? state.run : idx.run || idx.runs[0]?.key || null;
  S.raw = state.raw === "1";
  $("rawCb").checked = S.raw;
  S.zoom = ZOOMS.includes(+state.zoom) ? +state.zoom : 1;
  $("zoomText").textContent = `${S.zoom}x`;
  const missing = idx.profile?.missing || [];
  $("setupBar").hidden = !missing.length;
  $("setupText").textContent = `This recording is not set up yet. Missing: ${missing.join(", ")}. Until then nothing is projected into the pictures and the tracker cannot run.`;
  S.i = 0;                                         // the last recording's place can lie beyond the end of this one
  S.selected = null;
  S.range = [null, null];
  S.chunks.clear();
  S.singles.clear();
  S.stripData.clear();
  const names = Object.keys(idx.strips || {});
  S.strips = new Set(names.filter((n) => DEFAULT_STRIPS.includes(n)));
  if (!S.strips.size) S.strips = new Set(names.slice(0, 3));
  $("notes").hidden = !idx.notes?.length;
  $("notes").textContent = (idx.notes || []).join("  |  ");
  timeline.reset(idx.duration_s);
  timeline.events = idx.events || [];
  timeline.spans = idx.spans || {};
  buildLayers();
  buildKinds();
  buildStripList();
  fillRuns();
  updateRange();
  layout();
  loadStrips();
  loadLead();
  S.i = -1;
  seek(momentAt(+state.t || 0));
}

// ------------------------------------------------------------------ moments
function momentAt(t) {                             // last moment at or before t
  const m = S.idx?.moments;
  if (!m?.length) return 0;
  let a = 0, b = m.length - 1;
  while (a < b) {
    const c = (a + b + 1) >> 1;
    if (m[c][0] <= t + 1e-6) a = c; else b = c - 1;
  }
  return a;
}

function moment(i) {                               // the server's answer for moment i, or null while it is not here
  return S.chunks.get(i - i % CHUNK)?.[i % CHUNK] || S.singles.get(i) || null;
}

// One moments request at a time, so a jump never waits behind a queue of older ones: first the moment under the cursor
// (alone, while not playing), then the wanted chunks in order.
function askMoments() {
  if (S.asking || !S.idx) return;
  const i = S.i, gen = S.gen, run = S.run, raw = S.raw, zoom = S.zoom;
  const alone = !S.playing && !moment(i);
  const from = alone ? i : S.wanted.find((f) => !S.chunks.has(f));
  if (from === undefined) return;
  S.asking = true;
  api(recUrl(`moments?from=${from}&n=${alone ? 1 : CHUNK}${run ? "&run=" + encodeURIComponent(run) : ""}${S.raw ? "&raw=1" : ""}${zoom === 1 ? "" : "&zoom=" + zoom}`)).then((a) => {
    S.asking = false;
    if (gen === S.gen && run === S.run && raw === S.raw && zoom === S.zoom) {
      const map = alone ? S.singles : S.chunks;
      if (alone) { if (a.moments.length) map.set(from, a.moments[0]); }
      else map.set(from, a.moments);
      while (map.size > 200) map.delete(map.keys().next().value);    // oldest first
      if (alone && !a.moments.length) return;
      redraw();
    }
    askMoments();
  }).catch((e) => {
    S.asking = false;
    status(`overlays: ${e.message}`);
    setTimeout(askMoments, 2000);
  });
}

// ------------------------------------------------------------------ cursor and playback
function seek(i, fromPlay) {
  if (!S.idx?.moments.length) return;
  i = Math.max(0, Math.min(S.idx.moments.length - 1, i));
  S.i = i;
  if (!fromPlay) S.playT = S.idx.moments[i][0];
  request();
  timeline.setCursor(S.idx.moments[i][0], fromPlay);
  redraw();
  saveState();
}

// say which pictures and overlays are wanted, the most urgent first
function request() {
  const m = S.idx.moments;
  const want = (around) => {
    const i = S.i, ahead = S.playing ? Math.ceil(60 * S.speed) : 20;   // 3 s ahead while playing
    const chunk = (k) => k - k % CHUNK;
    const chunks = [chunk(i)];
    if (S.playing) for (let k = i + CHUNK; k < Math.min(m.length, i + ahead + CHUNK); k += CHUNK) chunks.push(chunk(k));
    else if (around) for (const k of [i + CHUNK, i - CHUNK]) if (k >= 0 && k < m.length) chunks.push(chunk(k));
    S.wanted = S.playing || around ? chunks : [];
    askMoments();
    CAMS.forEach((cam, c) => {
      const src = S.cams[cam];
      if (!src) return;
      const pics = [m[i][c + 1]];
      if (S.playing && slowMode()) pics.unshift(m[Math.max(i, S.next)][c + 1]);
      // the very next picture first: a group shorter than the 20 step below (at a minute's edge) is otherwise never asked for
      else if (S.playing) for (const k of [1, ...Array.from({ length: Math.floor(Math.min(ahead, 160) / 20) }, (_, n) => 20 * n + 20)]) pics.push(m[i + k]?.[c + 1]);
      else if (around) pics.push(m[i + 20]?.[c + 1], m[i - 20]?.[c + 1]);
      src.want(pics);
    });
  };
  clearTimeout(S.settle);
  want(false);
  if (!S.playing) S.settle = setTimeout(() => want(true), 200);      // neighbours only once the cursor rests
}

const slowMode = () => Object.values(S.cams).some((c) => c?.slow);

function picturesReady(i) {
  return CAMS.every((cam, c) => {
    const p = S.idx.moments[i][c + 1];
    return p === null || !S.cams[cam] || S.cams[cam].get(p) !== null;
  }) && moment(i) !== null;
}

function play() {
  if (!S.idx) return;
  if (S.i >= S.idx.moments.length - 1) seek(0);
  S.playing = true;
  S.playT = S.idx.moments[S.i][0];
  S.next = 0;
  S.last = performance.now();
  $("bPlay").textContent = "Pause";
  request();
  requestAnimationFrame(step);
}

function pause() {
  S.playing = false;
  $("bPlay").textContent = "Play";
}

function step(now) {
  if (!S.playing) return;
  const m = S.idx.moments;
  S.playT += Math.max(0, Math.min(0.1, (now - S.last) / 1000)) * S.speed;
  S.last = now;
  const due = momentAt(S.playT);
  if (slowMode()) {                                // pictures come one by one: keep real time and skip between them
    if (S.next > S.i && picturesReady(S.next)) seek(S.next, true);
    if (due > S.i && S.next <= S.i) { S.next = due; request(); }
  } else if (due > S.i) {
    if (picturesReady(due)) seek(due, true);
    else {                                         // wait for decoding: hold the clock, skip nothing
      if (picturesReady(S.i + 1)) seek(S.i + 1, true);
      S.playT = m[Math.min(S.i + 1, m.length - 1)][0];
      request();
    }
  }
  if (S.i >= m.length - 1) return pause();
  requestAnimationFrame(step);
}

// ------------------------------------------------------------------ drawing
let pending = 0;
function redraw() {
  if (!pending) pending = requestAnimationFrame(() => { pending = 0; drawAll(); });
}

const commands = (data, pane) => data ? S.idx.layers.filter((l) => S.layers.has(l.name)).map((l) => data.layers[l.name]?.[pane]).filter(Boolean) : [];

// A pane never shows overlays of another moment than its picture: while a new picture is being decoded the old one stays,
// with the old moment's overlays.
function drawAll() {
  if (!S.idx) return;
  CAMS.forEach((cam, c) => drawCamera(panes[cam], c));
  drawTop(panes.top);
  side();
}

function begin(pane) {
  const ctx = pane.canvas.getContext("2d");
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, pane.canvas.width, pane.canvas.height);
  ctx.setTransform(pane.canvas.width / pane.size[0], 0, 0, pane.canvas.height / pane.size[1], 0, 0);
  return ctx;
}

function banner(ctx, pane, text, colour) {
  ctx.font = "bold 24px system-ui, sans-serif";
  ctx.textBaseline = "bottom";
  ctx.textAlign = "center";
  ctx.lineWidth = 5;
  ctx.strokeStyle = "#000";
  ctx.strokeText(text, pane.size[0] / 2, pane.size[1] - 12);
  ctx.fillStyle = colour;
  ctx.fillText(text, pane.size[0] / 2, pane.size[1] - 12);
  ctx.textAlign = "left";
}

function drawCamera(pane, c) {
  const src = S.cams[pane.name], target = S.idx.moments[S.i];
  const usePictures = S.layers.has("pictures");
  let i = S.i, bitmap = null;
  if (src && target[c + 1] !== null && usePictures) {
    bitmap = src.get(target[c + 1]);
    if (bitmap === null) {                                      // not decoded yet: keep what is shown
      if (pane.shown === null) return;
      i = pane.shown;
      const p = S.idx.moments[i][c + 1];
      bitmap = p === null ? null : src.get(p);
      if (bitmap === null) return;
    }
  }
  const ctx = begin(pane), data = moment(i), picture = S.idx.moments[i][c + 1];
  if (bitmap && bitmap !== "damaged") ctx.drawImage(bitmap, 0, 0, pane.size[0], pane.size[1]);
  else {
    ctx.fillStyle = usePictures ? "#280000" : "#000";
    ctx.fillRect(0, 0, pane.size[0], pane.size[1]);
  }
  const broken = picture === null || !src || bitmap === "damaged";
  if (bitmap !== "damaged") Paint.draw(ctx, commands(data, pane.name), S.selected);
  const message = !src || picture === null ? "no picture" : bitmap === "damaged" ? "picture damaged" : data?.messages?.[pane.name];
  if (message) banner(ctx, pane, message, broken ? "#ff8080" : "#d0d0d0");
  if (!data) {
    ctx.fillStyle = "#ffc85a";
    ctx.beginPath(); ctx.arc(pane.size[0] - 16, 16, 6, 0, 2 * Math.PI); ctx.fill();   // overlays not here yet
  }
  pane.shown = i;
  pane.canvas.dataset.moment = i;
  pane.canvas.dataset.frameId = broken ? "" : S.idx.cameras[pane.name].pictures[picture][4];
}

function drawTop(pane) {
  const data = moment(S.i);
  if (!data) return;                               // keep the old one for the few ms until it arrives
  const ctx = begin(pane);
  Paint.draw(ctx, commands(data, "top"), S.selected);
  if (data.messages?.top) banner(ctx, pane, data.messages.top, "#ff8080");
  pane.shown = S.i;
  pane.canvas.dataset.moment = S.i;
}

function rows(table, list) {
  table.replaceChildren(...list.map(([k, v]) => {
    const tr = document.createElement("tr");
    for (const text of [k, v]) {
      const td = document.createElement("td");
      td.textContent = text;
      tr.append(td);
    }
    return tr;
  }));
}

const show = (v) => v === null || v === undefined ? "-" : typeof v === "number" ? String(Math.round(v * 100) / 100)
  : Array.isArray(v) ? v.map(show).join(", ") : typeof v === "object" ? JSON.stringify(v) : String(v);

function side() {
  const t = S.idx.moments[S.i][0], data = moment(S.i), info = data?.info || {};
  $("clock").textContent = `${fmtTime(t)} / ${fmtTime(S.idx.duration_s, 0)}`;
  const frame = (cam) => {
    const p = S.idx.moments[S.i][CAMS.indexOf(cam) + 1];
    return p === null ? "no picture" : String(S.idx.cameras[cam].pictures[p][4]);
  };
  rows($("cursor"), [
    ["time", `${t.toFixed(2)} s`],
    ["speed", info.speed === null || info.speed === undefined ? "-" : `${info.speed.toFixed(1)} m/s = ${(info.speed * 2.23694).toFixed(0)} mph`],
    ["side zone", info.zone || "no data"],
    ["comma lead", info.lead || "-"],
    ["front frame", frame("front")],
    ["rear frame", frame("rear")],
  ]);
  $("selTitle").hidden = !S.selected;
  if (S.selected) {
    const ref = data?.refs?.[S.selected];
    $("selTitle").textContent = `Selected: ${S.selected}`;
    rows($("selected"), ref ? Object.entries(ref).map(([k, v]) => [k, show(v)]) : [["", "not there at this moment"]]);
  } else rows($("selected"), []);
  const run = S.idx.runs.find((r) => r.key === S.run);
  $("honesty").hidden = !(run?.comma_lanes && [...S.layers].some((n) => n.startsWith("comma_lane")));
}

// ------------------------------------------------------------------ layers, runs, strips, events
// listed by group (the server's list is in drawing order); the keys 1..9 follow what is listed
const listedLayers = () => {
  const groups = [...new Set(S.idx.layers.map((l) => l.group))];
  return groups.flatMap((g) => S.idx.layers.filter((l) => l.group === g));
};

function buildLayers() {
  const box = $("layers");
  box.replaceChildren();
  let group = null;
  listedLayers().forEach((l, n) => {
    if (l.group !== group) {
      group = l.group;
      const h = document.createElement("div");
      h.className = "group";
      h.textContent = group;
      box.append(h);
    }
    const label = document.createElement("label");
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = S.layers.has(l.name);
    cb.dataset.layer = l.name;
    cb.addEventListener("change", () => setLayer(l.name, cb.checked));
    label.append(cb, l.label);
    if (n < 9) {
      const k = document.createElement("kbd");
      k.textContent = n + 1;
      label.append(k);
    }
    box.append(label);
  });
}

function setLayer(name, on) {
  if (on) S.layers.add(name); else S.layers.delete(name);
  const cb = $("layers").querySelector(`input[data-layer="${CSS.escape(name)}"]`);
  if (cb) cb.checked = on;
  redraw();
  saveState();
}

function fillRuns() {
  const sel = $("runSel");
  sel.replaceChildren();
  if (!S.idx.runs.length) sel.append(new Option("no tracker output yet", ""));
  else if (!S.run) sel.append(new Option("none for the usual settings", ""));
  for (const r of S.idx.runs) {
    const o = new Option(`${r.label}${r.current ? "" : ` (${r.stale})`}`, r.key);
    o.title = `${r.created || ""}\n` + Object.entries(r.stats || {}).map(([k, v]) => `${k}: ${show(v)}`).join("\n");
    sel.append(o);
  }
  sel.value = S.run || "";
  const picked = S.idx.runs.find((r) => r.key === S.run);
  // the calibration check of the picked run: every state has a bar and its own look; there is no "passed".
  // Broken tracker output has its own red bar, so that it never colours the calibration's
  const check = picked?.calcheck || "", broken = picked?.stats?.output_warnings || [];
  const head = { "failed": "CALIBRATION CHECK FAILED for this tracker run: ", "not checked": "CALIBRATION NOT CHECKED for this tracker run: ",
    "earlier version": "CALIBRATION NOT CHECKED BY THIS VERSION (this is not a pass): ",
    "not enough data": "CALIBRATION CHECK: NOT ENOUGH DATA (this is not a pass). ",
    "no gross error": "NO GROSS ERROR FOUND; this does not certify the calibration. " }[check];
  $("calWarn").hidden = !head;
  $("calWarn").className = { "not checked": "unchecked", "earlier version": "unchecked", "not enough data": "thin", "no gross error": "quiet" }[check] || "";
  $("calWarn").textContent = head ? head + picked.calnote : "";
  $("outWarn").hidden = !broken.length;
  $("outWarn").textContent = broken.join("  |  ");
  sel.title = sel.selectedOptions[0]?.title || "";
  $("computeBtn").disabled = !!S.idx.can_compute;
  $("computeBtn").title = S.idx.can_compute || "";
}

function setRaw(on) {
  S.raw = on;
  $("rawCb").checked = on;
  S.chunks.clear();
  S.singles.clear();
  for (const p of Object.values(panes)) p.shown = null;
  if (S.idx) seek(S.i);
}

function setZoom(step) {
  const n = Math.max(0, Math.min(ZOOMS.length - 1, ZOOMS.indexOf(S.zoom) + step));
  if (ZOOMS[n] === S.zoom) return;
  S.zoom = ZOOMS[n];
  $("zoomText").textContent = `${S.zoom}x`;
  S.chunks.clear();
  S.singles.clear();
  if (S.idx) { seek(S.i); saveState(); }
}

function setRun(key) {
  S.run = key || null;
  S.chunks.clear();
  S.singles.clear();
  S.stripData.clear();
  for (const p of Object.values(panes)) p.shown = null;
  fillRuns();
  loadStrips();
  loadLead();
  seek(S.i);
}

function buildStripList() {
  $("stripList").replaceChildren(...Object.entries(S.idx.strips || {}).map(([name, s]) => {
    const label = document.createElement("label");
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = S.strips.has(name);
    cb.addEventListener("change", () => { if (cb.checked) S.strips.add(name); else S.strips.delete(name); loadStrips(); });
    label.append(cb, s.title || name);
    return label;
  }));
}

function loadStrips() {
  const gen = S.gen, run = S.run;
  const names = Object.keys(S.idx.strips || {}).filter((n) => S.strips.has(n));
  const put = () => {
    if (gen !== S.gen || run !== S.run) return;
    timeline.set({ strips: names.filter((n) => S.strips.has(n)).map((n) => S.stripData.get(n)
      || { title: S.idx.strips[n].title || n, series: [], note: "loading..." }) });
  };
  put();
  for (const name of names) {
    const meta = S.idx.strips[name];
    if (S.stripData.has(name)) continue;
    if (meta.needs_run && !run) {
      S.stripData.set(name, { title: meta.title || name, series: [], note: "needs tracker output" });
      put();
      continue;
    }
    api(recUrl(`strip?name=${encodeURIComponent(name)}${run ? "&run=" + encodeURIComponent(run) : ""}&t0=0&t1=${S.idx.duration_s}`))
      .then((d) => { if (gen === S.gen && run === S.run) { S.stripData.set(name, d); put(); } })
      .catch((e) => { if (gen === S.gen && run === S.run) { S.stripData.set(name, { title: meta.title || name, series: [], note: e.message }); put(); } });
  }
}

function loadLead() {
  const gen = S.gen, run = S.run, box = $("leadBox");
  box.hidden = true;
  if (!run) return;
  api(recUrl(`lead?run=${encodeURIComponent(run)}&source=model`)).then((d) => {
    if (gen !== S.gen || run !== S.run) return;
    box.hidden = false;
    rows($("leadSum"), Object.entries(d.summary || {}).map(([k, v]) => [k.replaceAll("_", " "), show(v)]));
    $("leadNote").textContent = d.note || "";
  }).catch(() => {});
}

function buildKinds() {
  const kinds = [...new Set((S.idx.events || []).map((e) => e.kind))];
  $("kinds").replaceChildren(...kinds.map((kind) => {
    const label = document.createElement("label");
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = true;
    cb.addEventListener("change", () => { if (cb.checked) timeline.hidden.delete(kind); else timeline.hidden.add(kind); timeline.draw(); });
    label.append(cb, kind);
    label.style.color = EVENT_COLOUR[kind] || "";
    return label;
  }));
}

function jumpEvent(dir) {
  if (!S.idx) return;
  const t = S.idx.moments[S.i][0];
  const list = timeline.shownEvents().slice().sort((a, b) => a.t - b.t);
  const ev = dir > 0 ? list.find((e) => momentAt(e.t) > S.i) : list.reverse().find((e) => e.t < t - 0.04 && momentAt(e.t) < S.i);
  if (!ev) return status("no further event");
  pause();
  seek(momentAt(ev.t));
  status(`${ev.kind}: ${ev.text}`);
}

function setRange(end) {                           // 0 = start, 1 = end, null = clear
  if (!S.idx) return;
  if (end === null) S.range = [null, null];
  else {
    S.range[end] = S.idx.moments[S.i][0];
    const other = S.range[1 - end];
    if (other !== null && (end === 0 ? other <= S.range[0] : other >= S.range[1])) S.range[1 - end] = null;
  }
  updateRange();
}

function updateRange() {
  const [a, b] = S.range;
  $("rangeText").textContent = a === null && b === null ? "no range chosen"
    : `${fmtTime(a ?? 0)} to ${fmtTime(b ?? S.idx.duration_s)}  (${((b ?? S.idx.duration_s) - (a ?? 0)).toFixed(1)} s)`;
  timeline.set({ range: [a, b] });
}

// ------------------------------------------------------------------ compute and export
function openCompute() {
  $("cCal").replaceChildren(new Option("the recording's own", ""), ...(S.idx.calibrations || []).map((c) => new Option(c, c)));
  $("computeDlg").showModal();
}

async function compute() {
  $("computeDlg").close();
  const gen = S.gen;
  status("");
  try {
    const { job } = await api(recUrl("replay"), { comma_lanes: $("cComma").checked, edge_mask: $("cEdge").checked, own_car: $("cOwn").checked, own_mask: $("cMask").checked,
      calibration: $("cCal").value || null });
    $("computeBtn").disabled = true;
    const result = await runJob(job, "computing tracker output");
    if (gen !== S.gen) return;
    if (!result) { fillRuns(); return status("computing cancelled"); }
    const idx = await api(recUrl("index"));
    if (gen !== S.gen) return;
    S.idx.runs = idx.runs;
    S.idx.events = timeline.events = idx.events || [];
    S.idx.strips = idx.strips;
    buildKinds();
    setRun(result.run);
  } catch (e) {
    status(e.message);
    fillRuns();
  }
}

function openExport() {
  if (!S.idx) return;
  pause();
  const t = S.idx.moments[S.i][0], [a, b] = S.range, d = S.idx.duration_s;
  $("eFrom").value = (a ?? (b === null ? t : Math.max(0, b - 60))).toFixed(1);
  $("eTo").value = (b ?? Math.min(d, +$("eFrom").value + 60)).toFixed(1);
  $("eLayers").textContent = "Layers as on screen: " + (S.idx.layers.filter((l) => S.layers.has(l.name)).map((l) => l.label).join(", ") || "none")
    + (S.layers.has("pictures") ? "" : ". Camera pictures are off: the overlays are exported on black.");
  if (!S.job) { $("eResult").textContent = ""; $("eReveal").hidden = true; }
  $("exportDlg").showModal();
}

async function doExport() {
  const t0 = +$("eFrom").value, t1 = +$("eTo").value, out = $("eResult");
  if (!(t1 > t0)) { out.textContent = "The end must be after the start."; return; }
  if (S.job) { out.textContent = "Another job is still running."; return; }
  $("eGo").disabled = true;
  $("eReveal").hidden = true;
  out.textContent = "Exporting... (this window can be closed, progress is at the top)";
  try {
    const { job } = await api(recUrl("export"), { t0, t1, layers: [...S.layers], fps: +$("eFps").value, run: S.run, raw: S.raw, size: $("eSize").value, zoom: S.zoom });
    const result = await runJob(job, "exporting video");
    if (!result) out.textContent = "Export cancelled.";
    else {
      S.lastExport = result.name;
      out.textContent = `Saved: ${result.windows_path || result.path}`;
      $("eReveal").hidden = false;
      status(`video saved: ${result.name}`);
    }
  } catch (e) {
    out.textContent = e.message;
  }
  $("eGo").disabled = false;
}

// ------------------------------------------------------------------ setting up a recording
const NUMBER_FIELDS = ["wheelbase", "front_overhang", "length", "width", "lens_height", "lens_side", "lens_back", "comma_x"];
const angleText = (a) => (a || []).map((x) => (+x).toFixed(2)).join(", ");

async function openSetup() {
  if (!S.idx) return;
  pause();
  try {
    const d = await api(recUrl("profile"));
    S.setup = d;
    const v = d.values;
    $("sFrom").textContent = `Filled in from ${d.from}.` + (d.missing.length ? ` Missing: ${d.missing.join(", ")}.` : "");
    for (const k of ["side", "front_camera", "comma_x_source", "note", ...NUMBER_FIELDS]) $(`s_${k}`).value = v[k] ?? "";
    for (const view of CAMS) {
      const lens = v[`lens_${view}`];
      $(`s_lens_${view}_now`).textContent = lens ? `(on file: ${[lens.cam, lens.utc].filter(Boolean).join(" ") || `fx ${(+lens.fx).toFixed(1)}`})` : "(none yet: needed)";
      $(`s_lens_${view}`).value = "";
      $(`s_angles_${view}`).value = angleText(v[`angles_${view}`]);
    }
    $("s_angles_file").value = "";
    $("sResult").textContent = "";
    $("setupDlg").showModal();
  } catch (e) {
    status(e.message);
  }
}

async function saveSetup() {
  const v = S.setup.values, values = {};
  for (const k of ["side", "front_camera", "comma_x_source", "note", ...NUMBER_FIELDS]) values[k] = $(`s_${k}`).value;
  const unquote = (x) => x.trim().replace(/^"|"$/g, "");
  for (const view of CAMS) {
    if (unquote($(`s_lens_${view}`).value)) values[`lens_${view}`] = unquote($(`s_lens_${view}`).value);
    const text = $(`s_angles_${view}`).value;
    if (text !== angleText(v[`angles_${view}`])) values[`angles_${view}`] = text.split(",").map((x) => x.trim() === "" ? null : +x);
  }
  if (unquote($("s_angles_file").value)) values.angles_file = unquote($("s_angles_file").value);
  $("sSave").disabled = true;
  try {
    await api(recUrl("profile"), { values });
    $("setupDlg").close();
    const t = S.idx.moments[S.i][0];
    await openRecording(S.rec, { t: String(t), layers: [...S.layers].join(",") });
  } catch (e) {
    $("sResult").textContent = e.message;
  }
  $("sSave").disabled = false;
}

// ------------------------------------------------------------------ layout, mouse, keys, address bar
function layout() {
  const main = $("main");
  const h = main.clientHeight, sideW = getComputedStyle($("side")).position === "absolute" ? 0 : $("side").offsetWidth;
  const w = main.clientWidth - sideW - 20;
  const big = main.querySelector(".pane.big");
  const sizes = {};
  if (main.classList.contains("large") && big) {
    const p = Object.values(panes).find((x) => x.el === big);
    const s = Math.min(w / p.size[0], h / p.size[1]);
    sizes[p.name] = [p.size[0] * s, p.size[1] * s];
  } else {
    const [fw, fh] = panes.front.size, [tw, th] = panes.top.size;
    const H = Math.max(100, Math.min(h, w / (tw / th + fw / fh / 2)));
    sizes.top = [H * tw / th, H];
    sizes.front = sizes.rear = [(H - 2) / 2 * fw / fh, (H - 2) / 2];
  }
  const dpr = window.devicePixelRatio || 1;
  for (const [name, [cw, ch]] of Object.entries(sizes)) {
    const c = panes[name].canvas;
    c.style.width = `${Math.floor(cw)}px`;
    c.style.height = `${Math.floor(ch)}px`;
    c.width = Math.round(cw * dpr);
    c.height = Math.round(ch * dpr);
    S.cams[name]?.setWidth(cw * dpr);
  }
  if (S.idx) { request(); redraw(); }
}

function toggleLarge(name) {
  const main = $("main"), pane = panes[name].el;
  const off = pane.classList.contains("big");
  for (const p of Object.values(panes)) p.el.classList.remove("big");
  main.classList.toggle("large", !off);
  if (!off) pane.classList.add("big");
  layout();
}

function tip(text, x, y) {
  const el = $("tip");
  el.hidden = !text;
  if (!text) return;
  el.textContent = text;
  el.style.left = `${Math.min(x + 12, innerWidth - el.offsetWidth - 4)}px`;
  el.style.top = `${Math.max(4, Math.min(y + 12, innerHeight - el.offsetHeight - 4))}px`;
}

function refUnder(pane, e) {
  if (!S.idx || pane.shown === null) return null;
  const k = pane.size[0] / pane.canvas.clientWidth;
  return Paint.pick(commands(moment(pane.shown), pane.name), e.offsetX * k, e.offsetY * k, 10 * k);
}

for (const pane of Object.values(panes)) {
  pane.canvas.addEventListener("click", (e) => { S.selected = refUnder(pane, e); if (S.selected) $("side").classList.add("open"); redraw(); });
  pane.canvas.addEventListener("dblclick", () => toggleLarge(pane.name));
  pane.canvas.addEventListener("mouseenter", () => { S.hover = pane.name; });
  pane.canvas.addEventListener("mousemove", (e) => {
    const ref = refUnder(pane, e), values = ref && moment(pane.shown)?.refs?.[ref];
    tip(ref ? [ref, ...Object.entries(values || {}).map(([k, v]) => `${k}: ${show(v)}`)].join("\n") : null, e.clientX, e.clientY);
  });
  pane.canvas.addEventListener("mouseleave", () => tip(null));
}

let saveTimer = 0;
function saveState() {
  if (saveTimer) return;
  saveTimer = setTimeout(() => {
    saveTimer = 0;
    if (!S.idx) return;
    const h = new URLSearchParams({ rec: S.rec, t: S.idx.moments[S.i][0].toFixed(2), layers: [...S.layers].join(",") });
    if (S.run) h.set("run", S.run);
    if (S.raw) h.set("raw", "1");
    if (S.zoom !== 1) h.set("zoom", S.zoom);
    history.replaceState(null, "", "#" + h);
  }, 400);
}

function readState(url = location.href) {
  return Object.fromEntries(new URLSearchParams(new URL(url).hash.slice(1)));
}

addEventListener("hashchange", (e) => {            // a pasted link (read from the event: our own saving may come first)
  const st = readState(e.newURL);
  if (!st.rec) return;
  clearTimeout(saveTimer);
  saveTimer = 0;
  if (st.rec !== S.rec || !S.idx) return openRecording(st.rec, st);
  pause();
  if (st.layers !== undefined) {
    S.layers = new Set(st.layers.split(",").filter(Boolean));
    buildLayers();
  }
  if (st.run && st.run !== S.run && S.idx.runs.some((r) => r.key === st.run)) setRun(st.run);
  if ((st.raw === "1") !== S.raw) setRaw(st.raw === "1");
  setZoom(ZOOMS.indexOf(ZOOMS.includes(+st.zoom) ? +st.zoom : 1) - ZOOMS.indexOf(S.zoom));
  seek(momentAt(+st.t || 0));
});

function changeSpeed(d) {
  const n = Math.max(0, Math.min(SPEEDS.length - 1, SPEEDS.indexOf(S.speed) + d));
  S.speed = SPEEDS[n];
  $("speedSel").value = S.speed;
}

const jump = (i) => { pause(); seek(i); };
const bySeconds = (s) => jump(momentAt(S.idx.moments[S.i][0] + s + (s > 0 ? 0.001 : -0.001)));

addEventListener("keydown", (e) => {
  if (e.ctrlKey || e.altKey || e.metaKey || document.querySelector("dialog[open]")) return;
  const el = e.target;
  if (el.tagName === "INPUT" && el.type !== "checkbox") {
    if (e.key === "Enter" && el.id === "folderPath") $("folderOk").click();
    return;
  }
  const k = e.key;
  let done = true;
  if (!S.idx) return;
  if (k === " ") { if (S.playing) pause(); else play(); }
  else if (k === "ArrowLeft") { if (e.shiftKey) bySeconds(-1); else jump(S.i - 1); }
  else if (k === "ArrowRight") { if (e.shiftKey) bySeconds(1); else jump(S.i + 1); }
  else if (k === "-") setZoom(1);
  else if (k === "+" || k === "=") setZoom(-1);
  else if (k === "ArrowUp") changeSpeed(1);
  else if (k === "ArrowDown") changeSpeed(-1);
  else if (k === "Home") jump(0);
  else if (k === "End") jump(S.idx.moments.length - 1);
  else if (k === "[") setRange(0);
  else if (k === "]") setRange(1);
  else if (k === "n") jumpEvent(1);
  else if (k === "p") jumpEvent(-1);
  else if (k === "f") toggleLarge(S.hover);
  else if (k === "Escape") { S.selected = null; redraw(); }
  else if (k >= "1" && k <= "9") {
    const l = listedLayers()[+k - 1];
    if (l) setLayer(l.name, !S.layers.has(l.name));
  } else done = false;
  if (done) e.preventDefault();
});
// keys belong to the player, not to the control that was clicked last
addEventListener("click", (e) => { if (e.target.closest("button, input[type=checkbox]")) document.activeElement?.blur(); });
addEventListener("change", (e) => { if (e.target.tagName === "SELECT" && !e.target.closest("dialog")) e.target.blur(); });

$("speedSel").replaceChildren(...SPEEDS.map((s) => new Option(`${s}x`, s)));
$("speedSel").value = 1;
$("speedSel").addEventListener("change", (e) => { S.speed = +e.target.value; });
$("bPlay").onclick = () => S.playing ? pause() : play();
$("bStart").onclick = () => jump(0);
$("bEnd").onclick = () => S.idx && jump(S.idx.moments.length - 1);
$("bBack").onclick = () => jump(S.i - 1);
$("bFwd").onclick = () => jump(S.i + 1);
$("bIn").onclick = () => setRange(0);
$("bOut").onclick = () => setRange(1);
$("bClear").onclick = () => setRange(null);
$("zoomOut").onclick = () => setZoom(1);
$("zoomIn").onclick = () => setZoom(-1);
panes.top.canvas.addEventListener("wheel", (e) => { e.preventDefault(); setZoom(e.deltaY > 0 ? 1 : -1); }, { passive: false });
$("sideBtn").onclick = () => $("side").classList.toggle("open");
$("recSel").onchange = (e) => e.target.value && openRecording(e.target.value);
$("runSel").onchange = (e) => setRun(e.target.value);
$("computeBtn").onclick = () => S.idx && openCompute();
$("setupBtn").onclick = openSetup;
$("setupBarBtn").onclick = openSetup;
$("sCancel").onclick = () => $("setupDlg").close();
$("sSave").onclick = saveSetup;
$("rawCb").onchange = (e) => setRaw(e.target.checked);
$("cCancel").onclick = () => $("computeDlg").close();
$("cGo").onclick = compute;
$("exportBtn").onclick = openExport;
$("eCancel").onclick = () => $("exportDlg").close();
$("eGo").onclick = doExport;
$("eReveal").onclick = () => api("/api/reveal", { name: S.lastExport }).catch((e) => { $("eResult").textContent = e.message; });
$("jobCancel").onclick = () => S.job && api(`/api/job/${S.job}/cancel`, {}).catch((e) => status(e.message));
$("addFolderBtn").onclick = () => { $("folderBox").hidden = !$("folderBox").hidden; $("folderPath").focus(); };
$("folderOk").onclick = async () => {
  try {
    fillRecordings(await api("/api/folders", { path: $("folderPath").value.trim().replace(/^"|"$/g, "") }));
    $("folderBox").hidden = true;
    $("folderPath").blur();
    status("");
  } catch (e) {
    status(e.message);
  }
};
new ResizeObserver(() => layout()).observe($("main"));

// for the headless tests: what is on screen
window.reviewState = () => ({
  rec: S.rec, i: S.i, t: S.idx?.moments[S.i]?.[0], moments: S.idx?.moments.length || 0, playing: S.playing, run: S.run, layers: [...S.layers],
  selected: S.selected, range: S.range, job: S.job, raw: S.raw, zoom: S.zoom, status: $("status").textContent,
  shown: Object.fromEntries(Object.values(panes).map((p) => [p.name, p.shown])),
  frameId: Object.fromEntries(CAMS.map((c) => [c, panes[c].canvas.dataset.frameId])),
  want: Object.fromEntries(CAMS.map((c, n) => {
    const p = S.idx?.moments[S.i]?.[n + 1];
    return [c, p === null || p === undefined ? "" : String(S.idx.cameras[c].pictures[p][4])];
  })),
  slow: Object.values(S.cams).some((c) => c?.slow),
});

(async () => {
  try {
    const answer = await api("/api/recordings");
    fillRecordings(answer);
    const st = readState();
    const first = st.rec || (answer.recordings.length === 1 ? answer.recordings[0].id : null);
    if (first) openRecording(first, st);
  } catch (e) {
    status(e.message);
  }
})();
