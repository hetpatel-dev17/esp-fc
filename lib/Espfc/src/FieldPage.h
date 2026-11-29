#pragma once

namespace Espfc::Field {
constexpr char FieldPage[] = R"FIELD(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP-FC Field</title>
<style>
:root{color-scheme:dark;font:16px system-ui;background:#111a22;color:#f0f5f7}
main{max-width:54rem;margin:auto;padding:1rem} h1{margin-bottom:.5rem}
section{background:#192631;border:1px solid #3a4b58;border-radius:.75rem;margin:1rem 0;padding:1rem}
form,.actions{display:flex;gap:.65rem;flex-wrap:wrap;align-items:end}
label{display:grid;gap:.25rem}input,button{font:inherit;border:1px solid #69808c;border-radius:.35rem;padding:.55rem}
input[type=number]{width:8rem}button{background:#293c4a;color:inherit}button:enabled{cursor:pointer}
canvas{display:block;width:100%;height:18rem;margin-top:1rem;background:#101920;border-radius:.5rem}
li{margin:.4rem 0;overflow-wrap:anywhere}a{color:#8edddd}small{color:#bdcdd5}
</style>
<main>
<h1>ESP-FC Field</h1>
<section aria-label="GPS">
<strong id="fix" role="status">Connecting to controller</strong>
<p id="position"></p><a id="map" hidden target="_blank" rel="noopener noreferrer">Open coordinates in OpenStreetMap</a>
<canvas id="plot" role="img" aria-label="North-up plot of GPS position and waypoint draft"></canvas>
<small>North up. Blue is the aircraft. Numbered points are draft waypoints.</small>
</section>
<section aria-label="Waypoint draft">
<h2>Waypoint draft</h2>
<p>Saved in this browser. Export the draft to share it.</p>
<form id="add">
<label>Latitude <input name="lat" type="number" required min="-90" max="90" step="any"></label>
<label>Longitude <input name="lon" type="number" required min="-180" max="180" step="any"></label>
<label>Relative altitude (m) <input name="alt" type="number" required min="0" max="500" step="any"></label>
<button>Add waypoint</button>
</form>
<ol id="points"></ol>
<div class="actions">
<button id="use" disabled>Use live coordinates</button><button id="save">Export JSON</button>
<label>Import JSON <input id="load" type="file" accept=".json,application/json"></label>
</div>
<p id="notice" role="status"></p>
</section>
</main>
<script>
const byId = id => document.getElementById(id);
const form = byId('add'), plot = byId('plot'), context = plot.getContext('2d');
const storageKey = 'espfc-waypoints-v1';
let points = [], live = null;
function validate(plan) {
  if (!plan || plan.version !== 1 || !Array.isArray(plan.waypoints) || plan.waypoints.length > 64)
    throw new Error('Expected a version 1 plan with up to 64 waypoints.');
  return plan.waypoints.map(point => {
    if (!point) throw new Error('A waypoint is missing.');
    const {lat, lon, alt} = point;
    if (![lat, lon, alt].every(Number.isFinite) || Math.abs(lat) > 90 || Math.abs(lon) > 180 || alt < 0 || alt > 500)
      throw new Error('Check waypoint coordinates and altitudes (0–500 m).');
    return {lat, lon, alt};
  });
}
try { points = validate(JSON.parse(localStorage.getItem(storageKey))).slice(); } catch {}
function updateDraft(next) {
  points = next;
  try {
    localStorage.setItem(storageKey, JSON.stringify({version:1, waypoints: points}));
    byId('notice').textContent = '';
  } catch { byId('notice').textContent = 'Browser storage unavailable. Export to keep this draft.'; }
  renderDraft();
}
function renderDraft() {
  byId('points').replaceChildren(...points.map((point, index) => {
    const row = document.createElement('li'), remove = document.createElement('button');
    remove.textContent = 'Remove';
    remove.setAttribute('aria-label', 'Remove waypoint ' + (index + 1));
    remove.onclick = () => updateDraft(points.filter((_, i) => i !== index));
    row.append(point.lat.toFixed(6) + ', ' + point.lon.toFixed(6) + ' · ' + point.alt + ' m ', remove);
    return row;
  }));
  draw();
}
function draw() {
  const w = plot.clientWidth, h = plot.clientHeight, dpr = devicePixelRatio || 1;
  if (!w || !h) return;
  plot.width = w*dpr; plot.height = h*dpr;
  context.scale(dpr,dpr);
  const origin = live || points[0];
  if (!origin) return;
  const project = p => [((p.lon-origin.lon+540)%360-180)*111320*Math.cos(origin.lat*Math.PI/180),
    (origin.lat-p.lat)*111320];
  const locations = points.map(project);
  const maxX = Math.max(15, ...locations.map(p=>Math.abs(p[0])));
  const maxY = Math.max(15, ...locations.map(p=>Math.abs(p[1])));
  const scale = Math.min((w-48)/2/maxX, (h-48)/2/maxY);
  const x = p => w/2 + p[0]*scale, y = p => h/2 + p[1]*scale;
  context.strokeStyle = '#2b4353'; context.beginPath();
  context.moveTo(w/2,0); context.lineTo(w/2,h);
  context.moveTo(0,h/2); context.lineTo(w,h/2); context.stroke();
  context.font = '13px system-ui'; context.fillStyle = '#c4d3db'; context.fillText('N ↑', 10, 20);
  context.strokeStyle = '#eebc67'; context.beginPath();
  locations.forEach((p,i) => i ? context.lineTo(x(p),y(p)) : context.moveTo(x(p),y(p)));
  context.stroke();
  locations.forEach((p,i) => {
    context.fillStyle = '#eebc67'; context.beginPath(); context.arc(x(p),y(p),9,0,2*Math.PI); context.fill();
    context.fillStyle = '#111a22'; context.fillText(i+1,x(p)-4,y(p)+4);
  });
  if (live) {
    context.fillStyle = '#61ccff'; context.beginPath(); context.arc(w/2,h/2,5,0,2*Math.PI); context.fill();
  }
}
function showGps(data) {
  const p = data?.position;
  live = p ? {lat:p.latE7/1e7, lon:p.lonE7/1e7} : null;
  byId('fix').textContent = !data ? 'Controller link lost' : !data.present ? 'Waiting for GPS data' :
    (live ? '3D fix' : 'Waiting for 3D fix') + ' · ' + data.satellites + ' satellites';
  byId('position').textContent = live ? live.lat.toFixed(7) + ', ' + live.lon.toFixed(7) +
    ' · GPS altitude ' + (p.altMm/1000).toFixed(1) + ' m · accuracy ' + (p.accuracyMm/1000).toFixed(1) + ' m' : '';
  byId('map').hidden = !live;
  if (live) byId('map').href = 'https://www.openstreetmap.org/?mlat=' + live.lat + '&mlon=' + live.lon +
    '#map=18/' + live.lat + '/' + live.lon;
  byId('use').disabled = !live;
  draw();
}
async function poll() {
  try {
    const response = await fetch('/gps',{cache:'no-store',signal:AbortSignal.timeout(1800)});
    if (!response.ok) throw new Error();
    showGps(await response.json());
  } catch { showGps(null); }
  setTimeout(poll,750);
}
form.onsubmit = event => {
  event.preventDefault();
  try {
    const {lat,lon,alt} = form.elements;
    updateDraft(validate({version:1,waypoints:[...points,{lat:lat.valueAsNumber,lon:lon.valueAsNumber,alt:alt.valueAsNumber}]}));
  } catch (error) { byId('notice').textContent = error.message; }
};
byId('use').onclick = () => {
  if (!live) return;
  form.elements.lat.value = live.lat;
  form.elements.lon.value = live.lon;
};
byId('save').onclick = () => {
  const url = URL.createObjectURL(new Blob([JSON.stringify({version:1,waypoints:points},null,2)],{type:'application/json'}));
  const anchor = document.createElement('a');
  anchor.href = url; anchor.download = 'espfc-waypoints.json'; anchor.click();
  setTimeout(() => URL.revokeObjectURL(url),1000);
};
byId('load').onchange = async event => {
  const file = event.target.files[0];
  if (!file) return;
  try {
    if (file.size > 16384) throw new Error('Plan file exceeds 16 KB.');
    updateDraft(validate(JSON.parse(await file.text())));
  } catch (error) { byId('notice').textContent = error.message; }
  event.target.value = '';
};
window.addEventListener('resize',draw);
renderDraft();
poll();
</script>
)FIELD";
}
