// Jitui Vanguard — original battle.training Armor controller (Season 3 "Combined Arms").
// Design: concentrated combined-arms push on the heavy centre objective, scout grabs the
// near flank early, drone spots for a support weapons, Dijkstra distance
// fields (terrain-speed aware, building-safe) for navigation, contact memory with
// velocity tracking, focus fire, lead shots, halt-to-shoot vs move dispersion,
// range-band positioning, artillery-warning dodges, friendly-fire lane checks,
// score-aware late-game hold/hunt, ammo resupply trips.
const FP = 65536, FULL = 4096;
const DRAFT = ["mbt","mbt","scout","scout"]

let R, MAP, SIDE, W, H;
let centre = null, nearFlank = null, farFlank = null; // {x,y,weight,radius,idx,field}
let spawnPt = null, enemySpawn = null;
let memory = new Map(), lastHp = new Map(), stuck = new Map(), backoff = new Map();
let lockId = 0, lockLostAt = -999;

const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (R.terrainSpeed[MAP.terrain[ty * W + tx]] ?? 0) > 0;
}
function passablePt(x, y) { return passableTile(Math.floor(x / FP), Math.floor(y / FP)); }

// 4-connected Dijkstra, integer costs (10 / speed), binary heap. Corner-safe by construction.
function makeField(gx, gy) {
  if (!passableTile(gx, gy)) {
    outer: for (let r = 1; r < 14; r++)
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
        if (passableTile(gx + dx, gy + dy)) { gx += dx; gy += dy; break outer; }
  }
  const F = new Int32Array(W * H).fill(1e9);
  const heap = [gy * W + gx]; F[gy * W + gx] = 0;
  const ts = R.terrainSpeed, terr = MAP.terrain;
  while (heap.length) {
    const top = heap[0], last = heap.pop();
    if (heap.length) {
      heap[0] = last; let i = 0;
      for (;;) { const l = 2 * i + 1, r = l + 1; let m = i;
        if (l < heap.length && F[heap[l]] < F[heap[m]]) m = l;
        if (r < heap.length && F[heap[r]] < F[heap[m]]) m = r;
        if (m === i) break; const t = heap[i]; heap[i] = heap[m]; heap[m] = t; i = m; }
    }
    const cx = top % W, cy = (top / W) | 0, cd = F[top];
    for (let k = 0; k < 4; k++) {
      const nx = cx + (k === 0 ? 1 : k === 1 ? -1 : 0), ny = cy + (k === 2 ? 1 : k === 3 ? -1 : 0);
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const sp = ts[terr[ny * W + nx]] ?? 0;
      if (sp <= 0) continue;
      const nd = cd + Math.round(10 / Math.min(sp, 1.6));
      const ni = ny * W + nx;
      if (nd < F[ni]) {
        F[ni] = nd; heap.push(ni);
        let i = heap.length - 1;
        while (i > 0) { const p = (i - 1) >> 1; if (F[heap[p]] <= F[heap[i]]) break; const t = heap[i]; heap[i] = heap[p]; heap[p] = t; i = p; }
      }
    }
  }
  return F;
}
function fieldWaypoint(F, x, y, gx, gy) {
  if (dist(x, y, gx, gy) < 2.4 * FP) return [gx, gy];
  const tx = clamp(Math.floor(x / FP), 0, W - 1), ty = clamp(Math.floor(y / FP), 0, H - 1);
  let best = null, bestV = F[ty * W + tx];
  for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (!passableTile(nx, ny)) continue;
    const v = F[ny * W + nx];
    if (v < bestV - 2) { bestV = v; best = [(nx + 0.5) * FP, (ny + 0.5) * FP]; }
  }
  return best || [gx, gy];
}
function drive(order, u, gx, gy, tick) {
  const spec = R.units[u.kind];
  let want = angTo(u.x, u.y, gx, gy);
  if (u.kind !== "drone") {
    const rad = want / FULL * 2 * Math.PI;
    if (!passablePt(u.x + Math.cos(rad) * FP * 1.7, u.y + Math.sin(rad) * FP * 1.7)) {
      for (const off of [256, -256, 512, -512, 768, -768, 1024, -1024]) {
        const a = (want + off) & (FULL - 1), r2 = a / FULL * 2 * Math.PI;
        if (passablePt(u.x + Math.cos(r2) * FP * 1.7, u.y + Math.sin(r2) * FP * 1.7)) { want = a; break; }
      }
    }
  }
  const d = angDiff(u.heading, want), ad = Math.abs(d);
  order.steer = clamp(Math.round(d / spec.turnRate * FP), -FP, FP);
  // reverse out when the goal is behind and close (kiting) instead of a slow U-turn
  if (ad > 1400 && dist(u.x, u.y, gx, gy) < 9 * FP && u.kind !== "drone") {
    order.throttle = -FP; order.steer = clamp(Math.round(angDiff(u.heading, (want + 2048) & 4095) / spec.turnRate * FP), -FP, FP);
  } else {
    order.throttle = Math.round(FP * (ad > 900 ? 0.2 : ad > 450 ? 0.6 : 1));
  }
  // stuck backoff
  const st = u.blocked ? (stuck.get(u.id) || 0) + 1 : 0;
  stuck.set(u.id, st);
  const b = backoff.get(u.id);
  if (b && tick < b.until) { order.throttle = -Math.round(FP * 0.75); order.steer = b.steer; }
  else if (st > 3 && u.kind !== "drone") backoff.set(u.id, { until: tick + 14, steer: ((u.id + (tick >> 4)) & 1) ? FP : -FP });
}
const VALUE = { missile: 5, artillery: 5, mbt: 4, apc: 3.5, engineer: 3, scout: 2.5, drone: 2 };

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },
  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side; W = MAP.width; H = MAP.height;
    spawnPt = [(MAP.spawns[SIDE][0] + 0.5) * FP, (MAP.spawns[SIDE][1] + 0.5) * FP];
    enemySpawn = [(MAP.spawns[1 - SIDE][0] + 0.5) * FP, (MAP.spawns[1 - SIDE][1] + 0.5) * FP];
    const objs = (h.objectives || []).map((o, idx) => ({ ...o, idx }));
    centre = objs.slice().sort((a, b) => b.weight - a.weight)[0] || { x: 64 * FP, y: 64 * FP, weight: 1, radius: 6 * FP, idx: -1 };
    const flanks = objs.filter(o => o !== centre).sort((a, b) =>
      dist(spawnPt[0], spawnPt[1], a.x, a.y) - dist(spawnPt[0], spawnPt[1], b.x, b.y));
    nearFlank = flanks[0] || centre; farFlank = flanks[1] || centre;
    for (const o of [centre, nearFlank]) {
      if (!o.field) o.field = makeField(clamp(Math.floor(o.x / FP), 0, W - 1), clamp(Math.floor(o.y / FP), 0, H - 1));
    }
    memory = new Map(); lastHp = new Map(); stuck = new Map(); backoff = new Map(); lockId = 0;
  },
  tick(o) {
    const orders = [];
    const alive = o.units.filter(u => u.alive);
    const fresh = [];
    for (const c of o.contacts) {
      const m = memory.get(c.id);
      let vx = m ? m.vx : 0, vy = m ? m.vy : 0;
      if (m && o.tick > m.last && o.tick - m.last <= 3) {
        const dt = o.tick - m.last;
        vx = 0.55 * vx + 0.45 * ((c.x - m.x) / dt);
        vy = 0.55 * vy + 0.45 * ((c.y - m.y) / dt);
      }
      const e = { id: c.id, kind: c.kind, x: c.x, y: c.y, vx, vy, hpFrac: c.hpFrac, last: o.tick, seenBy: c.seenBy || [] };
      memory.set(c.id, e); fresh.push(e);
    }
    for (const [id, m] of memory) if (o.tick - m.last > 400) memory.delete(id);
    const remembered = [...memory.values()].filter(m => o.tick - m.last > 2 && o.tick - m.last <= 250);

    const ahead = o.score[SIDE] - o.score[1 - SIDE];
    const centreState = centre.idx >= 0 ? o.objectives[centre.idx] : null;
    const flankState = nearFlank.idx >= 0 ? o.objectives[nearFlank.idx] : null;
    const anchor = alive.find(u => u.kind === "mbt") || alive.find(u => u.kind === "apc") || alive[0];

    // focus target: weakest valuable contact
    let focus = null, fs = -1e9;
    for (const c of fresh) {
      const s = (VALUE[c.kind] || 2) * 2 - (c.hpFrac / FP) * 6;
      if (s > fs) { fs = s; focus = c; }
    }
    // sticky missile lock
    const lockAlive = fresh.find(c => c.id === lockId);
    if (lockAlive) lockLostAt = o.tick;
    else if (o.tick - lockLostAt > 25) lockId = focus ? focus.id : 0;

    for (const u of alive) {
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const hurt = (lastHp.get(u.id) ?? u.hp) > u.hp;
      lastHp.set(u.id, u.hp);
      let near = null, nearD = Infinity, target = null, ts = -1e9, targetD = Infinity;
      for (const c of fresh) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < nearD) { nearD = d; near = c; }
        let s = (VALUE[c.kind] || 2) * 2.2 - (c.hpFrac / FP) * 7 - d / FP * 0.05;
        if (focus && c.id === focus.id) s += 2.5;
        if (u.kind === "mbt" && c.kind === "drone") s -= 8;
        if ((u.kind === "scout" || u.kind === "apc") && c.kind === "drone") s += 2;
        if (s > ts) { ts = s; target = c; targetD = d; }
      }
      const combat = near && nearD < 38 * FP;
      const onCentre = dist(u.x, u.y, centre.x, centre.y) < centre.radius;

      // ---- goal ----
      let goal = null, field = null;
      const dry = u.ammo === 0 || (u.kind === "mbt" && u.ammo > 0 && u.ammo <= 2 && !combat);
      if (dry && !combat) goal = spawnPt;
      else if (u.kind === "drone") {
        const aa = fresh.filter(c => c.kind === "scout" || c.kind === "apc")
          .sort((a, b) => dist(u.x, u.y, a.x, a.y) - dist(u.x, u.y, b.x, b.y))[0];
        if (aa && dist(u.x, u.y, aa.x, aa.y) < 16 * FP) goal = [u.x * 2 - aa.x, u.y * 2 - aa.y];
        else if (focus) {
          const a = Math.atan2(u.y - focus.y, u.x - focus.x) + 0.014;
          goal = [focus.x + Math.cos(a) * 23 * FP, focus.y + Math.sin(a) * 23 * FP];
        } else {
          const t = o.tick < 800 ? 0.30 : 0.12;
          goal = [centre.x + (enemySpawn[0] - centre.x) * t, centre.y + (enemySpawn[1] - centre.y) * t];
        }
      } else if (u.kind === "scout") {
        const flankOurs = flankState && flankState.owner === SIDE && flankState.state === "held";
        if (!combat && o.tick < 1400 && !flankOurs) { goal = [nearFlank.x, nearFlank.y]; field = nearFlank.field; }
        else if (combat && target) {
          const dT = targetD / FP;
          if (dT > 16) goal = [target.x, target.y];
          else if (dT < 10.5) goal = [u.x + (u.x - target.x) * 0.6, u.y + (u.y - target.y) * 0.6];
          // cohesion: don't stray far from anchor
          if (anchor && u.id !== anchor.id && dist(u.x, u.y, anchor.x, anchor.y) > 20 * FP) goal = [anchor.x, anchor.y];
        } else if (!combat && o.tick >= 1400 && flankOurs && ahead > 150 && o.tick > 2600) {
          goal = [nearFlank.x, nearFlank.y]; field = nearFlank.field; // guard the flank late while ahead
        } else { goal = [centre.x, centre.y]; field = centre.field; }
      } else if (combat && target) {
        const dT = targetD / FP;
        const band = u.kind === "mbt" ? [15, 24] : u.kind === "missile" ? [17, 33] :
                     u.kind === "artillery" ? [24, 50] : u.kind === "apc" ? [8, 12.5] : [5, 8];
        if (onCentre && u.kind !== "missile" && u.kind !== "artillery" && dT >= band[0] * 0.6) {
          goal = null; // hold the point, shoot
        } else if (dT > band[1]) {
          const f = (dT - (band[0] + band[1]) / 2) / dT;
          goal = [u.x + (target.x - u.x) * f, u.y + (target.y - u.y) * f];
        } else if (dT < band[0]) {
          const f = (band[0] - dT + 2) / Math.max(dT, 1);
          goal = [u.x + (u.x - target.x) * f, u.y + (u.y - target.y) * f];
          if (onCentre && u.kind === "mbt") goal = null; // MBT brawls on the point
        }
        if (goal && o.tick > 3200 && ahead > 350 && dist(goal[0], goal[1], centre.x, centre.y) > 24 * FP)
          goal = [centre.x, centre.y];
      } else {
        // staging at centre, support kinds parked on the spawn side
        const back = u.kind === "missile" ? 11 : u.kind === "artillery" ? 20 : u.kind === "engineer" ? 4 : 0;
        if (back) {
          const d = dist(spawnPt[0], spawnPt[1], centre.x, centre.y) || 1;
          goal = [centre.x + (spawnPt[0] - centre.x) / d * back * FP, centre.y + (spawnPt[1] - centre.y) / d * back * FP];
          if (!passablePt(goal[0], goal[1])) goal = [centre.x, centre.y];
        } else goal = [centre.x, centre.y];
        field = centre.field;
        if (o.tick > 3200 && ahead < -250 && remembered.length && u.kind !== "apc") {
          const m = remembered[remembered.length - 1];
          goal = [m.x, m.y]; field = null;
        }
      }
      // dodge incoming artillery
      let dodging = false;
      if (u.kind !== "drone") for (const inc of o.incoming || []) {
        if (inc.ticks <= 24 && dist(u.x, u.y, inc.x, inc.y) < 4.5 * FP) {
          const a = Math.atan2(u.y - inc.y, u.x - inc.x) + Math.PI / 2;
          goal = [u.x + Math.cos(a) * 7 * FP, u.y + Math.sin(a) * 7 * FP];
          field = null; dodging = true; break;
        }
      }
      if (o.canMove) {
        if (goal && (dist(u.x, u.y, goal[0], goal[1]) > 1.3 * FP || dodging)) {
          const wp = field && u.kind !== "drone" ? fieldWaypoint(field, u.x, u.y, goal[0], goal[1]) : goal;
          drive(order, u, wp[0], wp[1], o.tick);
        } else {
          order.throttle = 0;
          if (target && (u.kind === "scout" || u.kind === "engineer" || u.kind === "mbt")) {
            const d = angDiff(u.heading, angTo(u.x, u.y, target.x, target.y));
            if (Math.abs(d) > 200) order.steer = clamp(Math.round(d / spec.turnRate * FP), -FP, FP);
          }
        }
      }

      // ---- weapons ----
      if (target) {
        const gun = spec.gun;
        if (gun.lockTicks) {
          const lt = fresh.find(c => c.id === lockId) || target;
          order.target = lt.id;
          order.aimAt = [lt.x, lt.y];
          const dL = dist(u.x, u.y, lt.x, lt.y);
          if (u.reload === 0 && u.ammo !== 0 && u.lockTarget === lt.id && u.lockTicks >= gun.lockTicks &&
              dL >= gun.minRange && dL <= gun.maxRange) order.fire = true;
        } else if (gun.mode === "direct") {
          const flight = targetD / (gun.shellSpeed || FP * 2);
          const px = Math.round(target.x + target.vx * flight), py = Math.round(target.y + target.vy * flight);
          order.aimAt = [px, py];
          const aligned = Math.abs(angDiff(u.turret, angTo(u.x, u.y, px, py))) <= 30;
          let laneClear = true;
          for (const a of alive) {
            if (a.id === u.id || a.kind === "drone") continue;
            const vx = px - u.x, vy = py - u.y, L2 = vx * vx + vy * vy || 1;
            const t = ((a.x - u.x) * vx + (a.y - u.y) * vy) / L2;
            if (t > 0.05 && t < 0.95 && dist(a.x, a.y, u.x + vx * t, u.y + vy * t) < 1.25 * FP) { laneClear = false; break; }
          }
          if (u.reload === 0 && u.ammo !== 0 && aligned && targetD <= gun.maxRange * 0.99 && target.seenBy.includes(u.id) && laneClear) {
            order.fire = true;
            if (u.kind === "mbt") order.steer = 0; // no steer dispersion on the firing tick
          }
        } else if (gun.mode === "indirect") {
          if (u.reload === 0 && u.ammo !== 0) {
            let bestC = null, bestN = -1;
            for (const c of fresh) {
              const d = dist(u.x, u.y, c.x, c.y);
              if (d < gun.minRange || d > gun.maxRange) continue;
              let n = 0; for (const c2 of fresh) if (dist(c.x, c.y, c2.x, c2.y) < 3.5 * FP) n++;
              if (n > bestN) { bestN = n; bestC = c; }
            }
            if (bestC) {
              const flight = 40 + dist(u.x, u.y, bestC.x, bestC.y) / FP;
              const px = Math.round(bestC.x + bestC.vx * flight), py = Math.round(bestC.y + bestC.vy * flight);
              let friendlyNear = false;
              for (const a of alive) if (dist(a.x, a.y, px, py) < 4 * FP) { friendlyNear = true; break; }
              if (!friendlyNear && (bestN >= 2 || Math.hypot(bestC.vx, bestC.vy) < FP * 0.07)) order.fire = [px, py];
            }
          }
          if (order.fire === undefined && spec.secondary && u.reload2 === 0 &&
              targetD <= spec.secondary.maxRange && target.seenBy.includes(u.id)) {
            order.aimAt = [target.x, target.y]; order.fire = true;
          }
        } else if (spec.secondary && u.reload2 === 0 && targetD <= spec.secondary.maxRange && target.seenBy.includes(u.id)) {
          order.fire = true;
        }
      }
      if (u.kind === "engineer" && u.charges) {
        if (u.charges.smoke > 0 && hurt && combat && nearD < 22 * FP) order.ability = "smoke";
        else if (u.charges.mine > 0 && onCentre && o.tick > 700 && !combat) order.ability = "mine";
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
