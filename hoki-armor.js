// hoki-armor — original battle.training Armor controller (Season 3 combined arms).
//
// Design, from the rules rather than from the starter:
//  * Draft MBT + 2xAPC + scout (12 pts). One APC sits on the heavy centre
//    (weight 4, APC capture x2 = 8 pts/tick once it opens), the second APC
//    banks the near flank then reinforces the centre, the fast scout steals
//    the far flank (sensor 30, anti-air, can kite tanks), and the MBT guards
//    the centre edge.
//  * Navigation uses Dijkstra distance fields precomputed in hello() over the
//    passability the rules declare (terrainSpeed[class] > 0, so buildings /
//    class 8 are walls), with terrain speed as edge cost: roads are cheap,
//    forest and fords expensive. Movement follows the field gradient, which
//    routes around rivers, ruins and city blocks instead of bumping them.
//  * Gunnery: focus fire on one scored target, lead by contact velocity and
//    shell speed, hold fire when the lane is blocked (ruin/building/forest/
//    ridge) or a friendly hull is in it (Season 3 friendly fire), and
//    stop-and-shoot: direct guns spread while moving, so hulls halt and face
//    the threat (front armour) as their reload completes, then move again.
//  * Holders orbit inside the objective radius instead of parking: a moving
//    APC is hard to hit with un-led shells, and it keeps scoring.
//  * Contact memory with velocity prediction, artillery-incoming dodges,
//    drone hunting for the anti-air guns (the MBT cannon cannot hit drones),
//    and kiting bands matched to each gun's range.

const FP = 65536;
const FULL = 4096;

let R = null;          // rules
let MAP = null;        // map
let SIDE = 0;
let OBJS = [];         // objectives from hello (positions fixed)
let CENTRE = -1;       // index of heavy centre objective
let NEAR = -1;         // flank nearer our spawn
let FAR = -1;          // flank nearer enemy spawn
let FIELDS = [];       // Dijkstra field per objective
let SPAWN_FIELD = null;
let OWN_SPAWN = [0, 0];
let FOE_SPAWN = [0, 0];
let ROLES = {};        // unit id -> role string
let MEM = {};          // contact id -> last seen {x,y,vx,vy,tick,kind,hpFrac}
let STUCK = {};        // unit id -> {until, dir} reverse-out manoeuvre
let DODGE = {};        // unit id -> {until, x, y}
let SMOKES = [];       // active smoke banks from the observation

const clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angleTo = (ax, ay, bx, by) =>
  Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
function angDiff(a, b) { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
const tileOf = (v) => Math.floor(v / FP);

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MAP.width + tx]] ?? 0) > 0;
}

// Dijkstra over passable tiles; cost of entering a tile is step / speedFactor,
// so the gradient prefers roads and avoids forest/fords. Seeds are tiles with
// initial distance 0 (an objective's disc, or a spawn tile).
const DIRS8 = [[1,0,1],[-1,0,1],[0,1,1],[0,-1,1],[1,1,1.414],[1,-1,1.414],[-1,1,1.414],[-1,-1,1.414]];
function buildField(seeds) {
  const W = MAP.width, H = MAP.height, N = W * H;
  const d = new Float64Array(N).fill(Infinity);
  const heap = new Int32Array(N);
  let hn = 0;
  const push = (idx) => {
    let i = hn++;
    heap[i] = idx;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (d[heap[p]] <= d[heap[i]]) break;
      const t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p;
    }
  };
  const pop = () => {
    const top = heap[0];
    heap[0] = heap[--hn];
    let i = 0;
    for (;;) {
      const l = i * 2 + 1, r = l + 1; let m = i;
      if (l < hn && d[heap[l]] < d[heap[m]]) m = l;
      if (r < hn && d[heap[r]] < d[heap[m]]) m = r;
      if (m === i) break;
      const t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m;
    }
    return top;
  };
  for (const s of seeds) {
    if (s < 0 || s >= N || d[s] === 0) continue;
    if (!passableTile(s % W, (s / W) | 0)) continue;
    d[s] = 0; push(s);
  }
  const terrain = MAP.terrain, speeds = R.terrainSpeed;
  while (hn > 0) {
    const ci = pop(), cd = d[ci];
    const cx = ci % W, cy = (ci / W) | 0;
    for (let k = 0; k < 8; k++) {
      const dx = DIRS8[k][0], dy = DIRS8[k][1];
      const nx = cx + dx, ny = cy + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      const sf = speeds[terrain[ni]] ?? 0;
      if (sf <= 0) continue;
      if (dx && dy && (speeds[terrain[cy * W + cx + dx]] ?? 0) <= 0 &&
          (speeds[terrain[(cy + dy) * W + cx]] ?? 0) <= 0) continue;
      const nd = cd + DIRS8[k][2] * FP / Math.max(FP * 0.2, sf);
      if (nd < d[ni]) { d[ni] = nd; push(ni); }
    }
  }
  return d;
}

function discSeeds(cx, cy, radiusTiles) {
  const seeds = [];
  const r = Math.ceil(radiusTiles);
  for (let ty = cy - r; ty <= cy + r; ty++)
    for (let tx = cx - r; tx <= cx + r; tx++)
      if (Math.hypot(tx - cx, ty - cy) <= radiusTiles && passableTile(tx, ty))
        seeds.push(ty * MAP.width + tx);
  if (!seeds.length && passableTile(cx, cy)) seeds.push(cy * MAP.width + cx);
  return seeds;
}

// Waypoint that descends a distance field from the unit's tile.
function fieldWaypoint(field, u, goalX, goalY, maxSteps = 4) {
  const W = MAP.width;
  if (dist(u.x, u.y, goalX, goalY) < 4 * FP) return [goalX, goalY];
  let cx = tileOf(u.x), cy = tileOf(u.y);
  let wx = goalX, wy = goalY;
  for (let step = 0; step < maxSteps; step++) {
    let bestD = field[cy * W + cx], bx = -1, by = -1;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const tx = cx + dx, ty = cy + dy;
      if (!passableTile(tx, ty)) continue;
      if (dx && dy && !passableTile(cx + dx, cy) && !passableTile(cx, cy + dy)) continue;
      const fd = field[ty * W + tx];
      if (fd < bestD - 0.001) { bestD = fd; bx = tx; by = ty; }
    }
    if (bx < 0) break;
    cx = bx; cy = by;
    wx = cx * FP + FP / 2; wy = cy * FP + FP / 2;
    if (bestD === 0) break;
  }
  return [wx, wy];
}

// Approximate line-of-fire check: ruins/buildings stop shells outright,
// 4+ forest tiles stop them, and a ridge well above the sight line does too.
function laneClear(x0, y0, x1, y1) {
  for (const sm of SMOKES) {
    const dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    if (!len2) continue;
    const t = ((sm.x - x0) * dx + (sm.y - y0) * dy) / len2;
    if (t < 0.05 || t > 0.95) continue;
    if (dist(sm.x, sm.y, x0 + dx * t, y0 + dy * t) < sm.radius * 0.85) return false;
  }
  const d = dist(x0, y0, x1, y1) / FP;
  const steps = Math.max(1, Math.ceil(d * 2));
  const h0 = MAP.heights[tileOf(y0) * MAP.width + tileOf(x0)] ?? 0;
  const h1 = MAP.heights[tileOf(y1) * MAP.width + tileOf(x1)] ?? 0;
  let forest = 0, lastForestTile = -1;
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const tx = tileOf(x0 + (x1 - x0) * t), ty = tileOf(y0 + (y1 - y0) * t);
    if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
    const idx = ty * MAP.width + tx;
    const cls = MAP.terrain[idx];
    if ((cls === 6 || cls === 8) && t > 0.08 && t < 0.92) return false;
    if (cls === 1 && idx !== lastForestTile) { forest++; lastForestTile = idx; if (forest >= 4) return false; }
    const lineH = h0 + (h1 - h0) * t + 14; // eye height + slack
    if ((MAP.ground ? MAP.ground[idx] : MAP.heights[idx]) > lineH + 26 && t > 0.1 && t < 0.9) return false;
  }
  return true;
}

function friendlyInLane(u, tx, ty, friends) {
  const dx = tx - u.x, dy = ty - u.y;
  const len2 = dx * dx + dy * dy;
  if (!len2) return false;
  for (const f of friends) {
    if (f.id === u.id || !f.alive) continue;
    if (R.units[f.kind] && R.units[f.kind].air) continue;
    const t = ((f.x - u.x) * dx + (f.y - u.y) * dy) / len2;
    if (t < 0.06 || t > 0.94) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(f.x, f.y, px, py) < 1.05 * FP) return true;
  }
  return false;
}

const KIND_VALUE = { missile: 62, artillery: 56, mbt: 50, apc: 36, scout: 30, engineer: 26, drone: 18 };

function pickTarget(u, contacts, tick) {
  const spec = R.units[u.kind];
  const gun = spec.gun && spec.gun.mode !== "none" ? spec.gun : spec.secondary;
  if (!gun) return null;
  let best = null, bestScore = -1;
  for (const c of contacts) {
    const cspec = R.units[c.kind];
    const isAir = !!(cspec && cspec.air);
    if (isAir && gun.antiAir === false) continue;      // flat cannon passes under drones
    const d = dist(u.x, u.y, c.x, c.y) / FP;
    let value = KIND_VALUE[c.kind] ?? 20;
    if (isAir && (u.kind === "scout" || u.kind === "apc")) value = 46; // blind the spotter
    if (u.kind === "apc" && c.kind === "mbt") value = 16;              // APC gun barely scratches it
    if (u.kind === "mbt") value = { scout: 46, apc: 44, missile: 58, artillery: 54, engineer: 32, mbt: 36 }[c.kind] ?? value;
    if (u.kind === "scout" && c.kind === "mbt") value = 14;
    // contesting an objective makes a target urgent
    for (const o of OBJS) if (dist(c.x, c.y, o.x, o.y) <= o.radius) { value += 22; break; }
    const score = value * (1.7 - (c.hpFrac / FP)) / (1 + d / 26);
    if (score > bestScore) { bestScore = score; best = c; }
  }
  return best;
}

// Drive toward a point. fieldIdx >= 0 routes via that objective's field;
// fieldIdx === -2 routes home; -1 is direct steering with obstacle fan.
function drive(order, u, gx, gy, fieldIdx, speedFrac, tick) {
  const spec = R.units[u.kind];
  let wx = gx, wy = gy;
  if (fieldIdx >= 0 && FIELDS[fieldIdx]) {
    [wx, wy] = fieldWaypoint(FIELDS[fieldIdx], u, gx, gy);
    if (!segmentPassable(u.x, u.y, wx, wy)) [wx, wy] = fieldWaypoint(FIELDS[fieldIdx], u, gx, gy, 1);
  } else if (fieldIdx === -2 && SPAWN_FIELD) {
    [wx, wy] = fieldWaypoint(SPAWN_FIELD, u, gx, gy);
    if (!segmentPassable(u.x, u.y, wx, wy)) [wx, wy] = fieldWaypoint(SPAWN_FIELD, u, gx, gy, 1);
  }
  else {
    // direct: score a fan of headings by goal progress and clear lookahead
    const want0 = angleTo(u.x, u.y, gx, gy);
    let bestScore = -Infinity;
    for (let off = -1024; off <= 1024; off += 128) {
      const a = (want0 + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
      const ca = Math.cos(rad), sa = Math.sin(rad);
      let clear = 0;
      for (const look of [1.1, 2.1, 3.1, 4.2]) {
        if (passableTile(tileOf(u.x + ca * look * FP), tileOf(u.y + sa * look * FP))) clear = look;
        else break;
      }
      const score = Math.cos(off / FULL * 2 * Math.PI) * 3 + Math.min(clear, 3.1);
      if (score > bestScore) {
        bestScore = score;
        wx = u.x + ca * 3 * FP; wy = u.y + sa * 3 * FP;
      }
    }
  }
  const want = angleTo(u.x, u.y, wx, wy);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  const align = Math.abs(d);
  order.throttle = Math.round(FP * speedFrac * (align > 900 ? 0.15 : align > 450 ? 0.55 : 1));
  if (u.blocked && tick > (STUCK[u.id]?.until ?? 0)) {
    STUCK[u.id] = { until: tick + 11, dir: (u.id % 2 ? 1 : -1) };
  }
  const st = STUCK[u.id];
  if (st && tick <= st.until) { order.throttle = -FP; order.steer = st.dir * FP; }
}

// Halt facing a threat (front armour, no move dispersion) or reverse away
// from it while keeping the front plate toward it.
function faceThreat(order, u, tx, ty, throttleFrac) {
  const spec = R.units[u.kind];
  const want = angleTo(u.x, u.y, tx, ty);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.round(FP * throttleFrac);
}

// Orbit point inside an objective: keeps a holder moving (hard to hit)
// while staying well within the scoring radius.
function segmentPassable(x0, y0, x1, y1) {
  const steps = Math.max(1, Math.ceil(dist(x0, y0, x1, y1) / FP * 2));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    if (!passableTile(tileOf(x0 + (x1 - x0) * t), tileOf(y0 + (y1 - y0) * t))) return false;
  }
  return true;
}

function orbitPoint(u, o, tick) {
  const dx = u.x - o.x, dy = u.y - o.y;
  const d = Math.max(1, Math.hypot(dx, dy));
  const r = o.radius * 0.62;
  for (const rot of [0.85, 0.45, 1.25, -0.85, 0.2, -0.45]) {
    const cos = Math.cos(rot), sin = Math.sin(rot);
    const px = Math.round(o.x + (dx * cos - dy * sin) / d * r);
    const py = Math.round(o.y + (dx * sin + dy * cos) / d * r);
    if (passableTile(tileOf(px), tileOf(py)) && segmentPassable(u.x, u.y, px, py)) return [px, py];
  }
  return [Math.round(o.x), Math.round(o.y)];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "apc", "apc", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.length >= d.min && pick.length <= d.max &&
      pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    OBJS = h.objectives || [];
    MEM = {}; STUCK = {}; DODGE = {}; ROLES = {};
    OWN_SPAWN = MAP.spawns[SIDE].map(v => v * FP + FP / 2);
    FOE_SPAWN = MAP.spawns[1 - SIDE].map(v => v * FP + FP / 2);
    // centre = heaviest objective; flanks split by distance to our spawn
    let order = OBJS.map((o, i) => i).sort((a, b) => OBJS[b].weight - OBJS[a].weight);
    CENTRE = order.length ? order[0] : -1;
    const flanks = order.slice(1).sort((a, b) =>
      dist(OWN_SPAWN[0], OWN_SPAWN[1], OBJS[a].x, OBJS[a].y) -
      dist(OWN_SPAWN[0], OWN_SPAWN[1], OBJS[b].x, OBJS[b].y));
    NEAR = flanks.length ? flanks[0] : CENTRE;
    FAR = flanks.length > 1 ? flanks[1] : NEAR;
    FIELDS = OBJS.map(o => buildField(discSeeds(tileOf(o.x), tileOf(o.y), Math.max(1.5, o.radius / FP * 0.8))));
    SPAWN_FIELD = buildField(discSeeds(tileOf(OWN_SPAWN[0]), tileOf(OWN_SPAWN[1]), 2));
    // roles in draft order: first APC takes centre, second the far flank
    const counts = {};
    for (const u of h.units || []) {
      const n = counts[u.kind] = (counts[u.kind] || 0) + 1;
      if (u.kind === "mbt") ROLES[u.id] = n === 1 ? "guard" : "guard2";
      else if (u.kind === "apc") ROLES[u.id] = n === 1 ? "centre" : "near";
      else if (u.kind === "scout") ROLES[u.id] = n === 1 ? "far" : "near";
      else ROLES[u.id] = "support";
    }
  },

  tick(o) {
    const tick = o.tick;
    SMOKES = o.smokes || [];
    const centreOpens = (R.objectives && R.objectives.centreOpensAt) || 0;
    // contact memory with velocity (speed is FP tiles/tick along heading)
    const seen = new Set();
    for (const c of o.contacts) {
      seen.add(c.id);
      const rad = c.heading / FULL * 2 * Math.PI;
      MEM[c.id] = {
        x: c.x, y: c.y, kind: c.kind, hpFrac: c.hpFrac, tick,
        vx: Math.cos(rad) * c.speed, vy: Math.sin(rad) * c.speed,
      };
    }
    const centreObj = CENTRE >= 0 ? (o.objectives[CENTRE] || OBJS[CENTRE]) : null;
    const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
    const late = tick > 3400;
    const orders = [];

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const role = ROLES[u.id] || "support";
      const target = pickTarget(u, o.contacts, tick);
      const tDist = target ? dist(u.x, u.y, target.x, target.y) / FP : Infinity;
      const gun = spec.gun && spec.gun.mode !== "none" ? spec.gun : spec.secondary;
      const gunRange = gun ? gun.maxRange / FP : 0;

      // --- decide a movement goal ---
      let goal = null, fieldIdx = -1, speedFrac = 1, orbit = null, holdFace = null, reverse = 0;
      const objGoal = (idx) => {
        const ob = OBJS[idx];
        return { x: ob.x, y: ob.y, idx };
      };
      if (role === "centre" && CENTRE >= 0) {
        const ob = OBJS[CENTRE];
        if (dist(u.x, u.y, ob.x, ob.y) <= ob.radius * 0.95) orbit = ob;
        else goal = objGoal(CENTRE);
      } else if (role === "far" && FAR >= 0) {
        const ob = OBJS[FAR];
        const foeMbtNear = o.contacts.some(c => c.kind === "mbt" && dist(u.x, u.y, c.x, c.y) < 23 * FP);
        const farState = o.objectives[FAR];
        if (tick > 1600 && farState && farState.owner === SIDE && centreObj && centreObj.state === "contested") {
          goal = objGoal(CENTRE);
        } else if (foeMbtNear && dist(u.x, u.y, ob.x, ob.y) <= ob.radius) {
          goal = objGoal(CENTRE); // kite the tank off its flank, toward our guard
        } else if (dist(u.x, u.y, ob.x, ob.y) <= ob.radius * 0.95) orbit = ob;
        else goal = objGoal(FAR);
      } else if (role === "near" && NEAR >= 0) {
        const ob = OBJS[NEAR];
        const centreContested = centreObj && centreObj.state === "contested";
        const droneSeen = o.contacts.some(c => c.kind === "drone");
        if ((tick > 750 && centreContested) || droneSeen && tick > 500) goal = objGoal(CENTRE);
        else if (dist(u.x, u.y, ob.x, ob.y) <= ob.radius * 0.95) orbit = ob;
        else goal = objGoal(NEAR);
      } else if (role === "guard" && CENTRE >= 0) {
        const ob = OBJS[CENTRE];
        // guard point: inside the radius, biased toward the enemy spawn
        const dx = FOE_SPAWN[0] - ob.x, dy = FOE_SPAWN[1] - ob.y;
        const dl = Math.max(1, Math.hypot(dx, dy));
        const gx = ob.x + dx / dl * ob.radius * 0.55, gy = ob.y + dy / dl * ob.radius * 0.55;
        if (dist(u.x, u.y, gx, gy) > 2.2 * FP) goal = { x: gx, y: gy, idx: CENTRE };
        else holdFace = [FOE_SPAWN[0], FOE_SPAWN[1]];
      } else if (role === "guard2" && FAR >= 0) {
        const ob = OBJS[FAR];
        if (dist(u.x, u.y, ob.x, ob.y) > ob.radius * 0.8) goal = objGoal(FAR);
        else holdFace = [FOE_SPAWN[0], FOE_SPAWN[1]];
      } else if (CENTRE >= 0) goal = objGoal(CENTRE);

      // --- combat movement overrides ---
      if (target && o.canMove) {
        const isAir = !!(R.units[target.kind] && R.units[target.kind].air);
        if (u.kind === "mbt" && !isAir) {
          const leash = CENTRE >= 0 ? dist(u.x, u.y, OBJS[CENTRE].x, OBJS[CENTRE].y) / FP : 0;
          if (tDist <= 34 && (leash < 22 || tDist <= 30)) {
            orbit = null;
            if (tDist < 13) { holdFace = [target.x, target.y]; reverse = -0.9; goal = null; }
            else if (tDist > 27) { goal = { x: target.x, y: target.y, idx: -1 }; }
            else if (u.reload <= 38) { holdFace = [target.x, target.y]; reverse = 0; goal = null; }
            else { goal = { x: target.x, y: target.y, idx: -1 }; speedFrac = 0.55; }
          }
        } else if (u.kind === "apc" && orbit && target.kind !== "mbt" && tDist <= 12.5 &&
                   !o.contacts.some(c => c.kind === "mbt" && dist(u.x, u.y, c.x, c.y) < 26 * FP)) {
          orbit = null; holdFace = [target.x, target.y]; goal = null; // duel soft target, still scoring
        } else if (u.kind === "scout") {
          if (isAir && tDist <= 30) {
            orbit = null;
            if (tDist > 15) goal = { x: target.x, y: target.y, idx: -1 };
            else if (tDist < 9) { holdFace = [target.x, target.y]; reverse = -1; goal = null; }
            else if (u.reload <= 6) { holdFace = [target.x, target.y]; goal = null; }
          } else if (!isAir && tDist <= 21 && (!orbit || tDist < 14)) { orbit = null;
            // kite ground guns: stay in the 15-17 band, halt to shoot
            if (tDist < 13.5) { holdFace = [target.x, target.y]; reverse = -1; goal = null; }
            else if (tDist > 17.5) goal = { x: target.x, y: target.y, idx: -1 };
            else if (u.reload <= 6) { holdFace = [target.x, target.y]; goal = null; }
          }
        } else if (u.kind === "apc" && !orbit) {
          if (target.kind !== "mbt" && tDist <= 17) {
            if (tDist > 12.5) goal = { x: target.x, y: target.y, idx: -1 };
            else if (tDist < 7 && !isAir) { holdFace = [target.x, target.y]; reverse = -0.9; goal = null; }
            else if (u.reload <= 8) { holdFace = [target.x, target.y]; goal = null; }
          }
        }
      }
      // badly hurt and not the centre holder: fall back toward spawn, still shooting
      if (u.hp < u.maxHp * 0.22 && role !== "centre" && !late && o.canMove) {
        const foeNear = o.contacts.some(c => dist(u.x, u.y, c.x, c.y) < 26 * FP);
        if (foeNear) { goal = { x: OWN_SPAWN[0], y: OWN_SPAWN[1], idx: -2 }; orbit = null; holdFace = null; }
      }
      // dodge incoming artillery
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < 4.2 * FP) {
          const a = angleTo(inc.x, inc.y, u.x, u.y) / FULL * 2 * Math.PI + Math.PI / 2;
          DODGE[u.id] = { until: tick + 16, x: u.x + Math.cos(a) * 7 * FP, y: u.y + Math.sin(a) * 7 * FP };
        }
      }
      const dodge = DODGE[u.id];
      if (dodge && tick <= dodge.until && o.canMove) {
        goal = { x: dodge.x, y: dodge.y, idx: -1 }; orbit = null; holdFace = null; speedFrac = 1;
      }

      if (o.canMove) {
        if (orbit) {
          const [ox, oy] = orbitPoint(u, orbit, tick);
          drive(order, u, ox, oy, -1, target && tDist < 30 ? 1 : 0.55, tick);
        } else if (goal) {
          drive(order, u, goal.x, goal.y, goal.idx, speedFrac, tick);
        } else if (holdFace) {
          faceThreat(order, u, holdFace[0], holdFace[1], reverse);
        } else {
          order.throttle = 0;
        }
      }

      // --- weapons ---
      if (target && gun) {
        const shellSpeed = Math.max(1, gun.shellSpeed || FP);
        const flight = dist(u.x, u.y, target.x, target.y) / shellSpeed;
        const rad = target.heading / FULL * 2 * Math.PI;
        const leadX = Math.round(target.x + Math.cos(rad) * target.speed * flight);
        const leadY = Math.round(target.y + Math.sin(rad) * target.speed * flight);
        order.aimAt = [leadX, leadY];
        const reload = spec.gun && spec.gun.mode !== "none" ? u.reload : u.reload2;
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, leadX, leadY))) <=
          Math.max(gun.aimTolerance || 0, 90);
        const inRange = tDist <= gunRange * 0.99 && tDist * FP >= (gun.minRange || 0);
        const steadyEnough = Math.abs(u.speed) < spec.maxSpeed * 0.35 || u.kind !== "mbt";
        if (reload === 0 && aimed && inRange && steadyEnough &&
            laneClear(u.x, u.y, leadX, leadY) &&
            !friendlyInLane(u, leadX, leadY, o.units)) {
          order.fire = [leadX, leadY];
        }
      } else if (gun && CENTRE >= 0) {
        // pre-aim toward the enemy approach while waiting
        order.aimAt = [Math.round(FOE_SPAWN[0]), Math.round(FOE_SPAWN[1])];
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
