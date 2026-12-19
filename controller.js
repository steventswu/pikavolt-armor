// PikavoltArmor — an original battle.training Armor controller (Season 3).
//
// Design: "volt pack" combined arms — two MBTs, a scout and a drone.
// The scout races a flank objective before the centre opens, the drone
// orbits as a spotter the MBTs shoot over, and the MBT pair anchors the
// heaviest point from mid-range, halting to shoot (Season 3 guns spread
// while moving). Navigation uses Dijkstra distance
// fields precomputed in hello() over the real passability rules
// (h.rules.terrainSpeed[class] > 0, so Season 3 buildings are walls), which
// routes around rivers, ruins and city blocks instead of bumping into them.
// Fire control shares one focus target, leads moving contacts, checks the
// firing lane for friendlies (Season 3 friendly fire) and refuses shots
// through buildings/ruins/ridges so finite MBT ammo is not wasted.
//
// Written from the public controller API docs; not derived from the starter.

const FP = 65536;
const FULL = 4096;
const DRAFT = ["mbt", "mbt", "scout", "drone"];

let R = null;          // rules
let MAP = null;        // map
let SIDE = 0;
let W = 0, H = 0;
let pass = null;       // Uint8Array passability per tile
let enterCost = null;  // Int32Array movement cost per tile
let fields = [];       // Dijkstra field per objective index
let spawnField = null; // field to own spawn (retreat / resupply)
let centreIdx = -1;    // objective nearest map centre
let memory = new Map(); // contact id -> last seen record
let backoffUntil = new Map();
let smokeReadyAt = 0;
let mineReadyAt = 0;
let lastSay = -999;

const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angleTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
const tileX = x => clamp(Math.floor(x / FP), 0, W - 1);
const tileY = y => clamp(Math.floor(y / FP), 0, H - 1);
function passableAt(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return pass[ty * W + tx] === 1;
}
function groundH(tx, ty) {
  const i = ty * W + tx;
  return MAP.ground ? MAP.ground[i] : MAP.heights[i];
}

// Dijkstra over passable tiles from a set of source tiles (cost 0).
function makeField(sources) {
  const field = new Float64Array(W * H).fill(Infinity);
  // Dial's algorithm: integer enter costs (36..220), so queued distances
  // always sit within a 220-wide window — a 512-bucket ring is the queue.
  // Much cheaper than a heap, which matters for hello()'s CPU budget.
  const BUCKETS = 512;
  const buckets = [];
  for (let b = 0; b < BUCKETS; b++) buckets.push([]);
  let queued = 0, cur = 0;
  const push = (c, i) => { buckets[c % BUCKETS].push(i); queued++; };
  for (const [sx, sy] of sources) {
    if (sx < 0 || sy < 0 || sx >= W || sy >= H) continue;
    const i = sy * W + sx;
    if (!pass[i] || field[i] === 0) continue;
    field[i] = 0; push(0, i);
  }
  while (queued > 0) {
    const bucket = buckets[cur % BUCKETS];
    if (!bucket.length) { cur++; continue; }
    const i = bucket.pop();
    queued--;
    const c = field[i];
    if (c !== cur) continue; // stale entry, a cheaper path already settled it
    const x = i % W, y = (i / W) | 0;
    for (let d = 0; d < 4; d++) {
      const nx = x + (d === 0 ? 1 : d === 1 ? -1 : 0);
      const ny = y + (d === 2 ? 1 : d === 3 ? -1 : 0);
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      if (!pass[ni]) continue;
      const nc = c + enterCost[ni];
      if (nc < field[ni]) { field[ni] = nc; push(nc, ni); }
    }
  }
  return field;
}

function fieldAt(field, x, y) {
  if (!field) return Infinity;
  return field[tileY(y) * W + tileX(x)];
}

// Pick a driving heading: descend the distance field when travelling,
// otherwise steer straight at the goal point, fanning around obstacles.
function driveHeading(u, goalX, goalY, field) {
  const direct = angleTo(u.x, u.y, goalX, goalY);
  if (field && dist(u.x, u.y, goalX, goalY) > 3 * FP) {
    let best = null, bestScore = Infinity;
    const here = fieldAt(field, u.x, u.y);
    for (let k = 0; k < 16; k++) {
      const a = k * (FULL / 16);
      const rad = a / FULL * 2 * Math.PI;
      const cx = Math.cos(rad), cy = Math.sin(rad);
      let ok = true;
      for (const r of [0.8, 1.6, 2.4]) {
        if (!passableAt(u.x + cx * r * FP, u.y + cy * r * FP)) { ok = false; break; }
      }
      if (!ok) continue;
      const px = u.x + cx * 2.4 * FP, py = u.y + cy * 2.4 * FP;
      const fv = fieldAt(field, px, py);
      if (!isFinite(fv)) continue;
      const score = fv + Math.abs(angDiff(u.heading, a)) * 0.004 + Math.abs(angDiff(direct, a)) * 0.002;
      if (score < bestScore) { bestScore = score; best = a; }
    }
    if (best !== null && bestScore < here + 400) return best;
  }
  // direct steering with obstacle fan
  for (const off of [0, 256, -256, 512, -512, 768, -768, 1024, -1024]) {
    const a = (direct + off) & (FULL - 1);
    const rad = a / FULL * 2 * Math.PI;
    if (passableAt(u.x + Math.cos(rad) * 1.6 * FP, u.y + Math.sin(rad) * 1.6 * FP)) return a;
  }
  return direct;
}

function setDrive(order, u, goalX, goalY, field, speedFrac) {
  const spec = R.units[u.kind];
  const want = driveHeading(u, goalX, goalY, field);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  const align = Math.cos(d / FULL * 2 * Math.PI);
  let t = speedFrac * (align > 0.85 ? 1 : align > 0.3 ? 0.55 : 0.18);
  order.throttle = clamp(Math.round(FP * t), -FP, FP);
}

// Line-of-sight / shell-path approximation: ruins & buildings block,
// a ridge well above both ends blocks, deep forest stops shells.
function laneClear(u, tx, ty) {
  const d = dist(u.x, u.y, tx, ty);
  const steps = Math.max(2, Math.floor(d / FP * 2));
  const h0 = groundH(tileX(u.x), tileY(u.y));
  const h1 = groundH(tileX(tx), tileY(ty));
  let forest = 0;
  for (let s = 1; s < steps; s++) {
    const f = s / steps;
    const x = u.x + (tx - u.x) * f, y = u.y + (ty - u.y) * f;
    const cx = tileX(x), cy = tileY(y);
    const cls = MAP.terrain[cy * W + cx];
    if (cls === 6 || cls === 8) return false;
    if (cls === 1) forest++;
    if (f > 0.12 && f < 0.88) {
      const lineH = h0 + (h1 - h0) * f;
      if (MAP.heights[cy * W + cx] > lineH + 26) return false;
    }
  }
  return forest < 22;
}

// Season 3 friendly fire: no friendly hull in the shell's path.
function friendlyInLane(u, tx, ty, friends) {
  for (const f of friends) {
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const vx = tx - u.x, vy = ty - u.y;
    const len2 = vx * vx + vy * vy;
    if (!len2) continue;
    const t = clamp(((f.x - u.x) * vx + (f.y - u.y) * vy) / len2, 0, 1);
    if (t < 0.08 || t > 0.98) continue;
    const px = u.x + vx * t, py = u.y + vy * t;
    if (dist(f.x, f.y, px, py) < 1.35 * FP) return true;
  }
  return false;
}

const KIND_VALUE = { mbt: 46, missile: 44, artillery: 42, apc: 34, engineer: 26, scout: 22, drone: 16 };
const IDEAL = { // preferred engagement distance, tiles [min, max]
  mbt: [15, 26], apc: [8, 13], scout: [11, 16], engineer: [4, 7],
  missile: [20, 34], artillery: [24, 52], drone: [20, 30],
};

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    W = MAP.width; H = MAP.height;
    pass = new Uint8Array(W * H);
    enterCost = new Int32Array(W * H);
    for (let i = 0; i < W * H; i++) {
      const sp = R.terrainSpeed[MAP.terrain[i]] ?? 0;
      pass[i] = sp > 0 ? 1 : 0;
      enterCost[i] = sp > 0 ? clamp(Math.round(64 * FP / sp), 36, 220) : 9999;
    }
    fields = (h.objectives || []).map(o => {
      const src = [];
      const r = Math.max(1, Math.floor((o.radius / FP) * 0.75));
      const cx = tileX(o.x), cy = tileY(o.y);
      for (let y = cy - r; y <= cy + r; y++)
        for (let x = cx - r; x <= cx + r; x++)
          if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r) src.push([x, y]);
      return makeField(src.length ? src : [[cx, cy]]);
    });
    const own = MAP.spawns[SIDE];
    spawnField = makeField([[own[0], own[1]]]);
    centreIdx = -1;
    let bestD = Infinity;
    (h.objectives || []).forEach((o, i) => {
      const d = dist(o.x, o.y, W * FP / 2, H * FP / 2);
      if (d < bestD) { bestD = d; centreIdx = i; }
    });
    memory = new Map();
    backoffUntil = new Map();
    smokeReadyAt = 0; mineReadyAt = 0; lastSay = -999;
  },

  tick(o) {
    const orders = [];
    const friends = o.units.filter(u => u.alive);
    const centreOpens = R.centreOpensAt ?? 500;

    // contact memory
    for (const c of o.contacts) {
      memory.set(c.id, { ...c, seenAt: o.tick });
    }
    for (const [id, m] of memory) if (o.tick - m.seenAt > 300) memory.delete(id);
    const remembered = [...memory.values()].filter(m => o.tick - m.seenAt <= 160);

    // shared focus target: killable + valuable + near the squad
    let cx = 0, cy = 0;
    for (const u of friends) { cx += u.x; cy += u.y; }
    if (friends.length) { cx /= friends.length; cy /= friends.length; }
    let focus = null, focusScore = -Infinity;
    for (const c of o.contacts) {
      const s = (KIND_VALUE[c.kind] ?? 20) + (1 - c.hpFrac / FP) * 70 - dist(cx, cy, c.x, c.y) / FP * 0.6;
      if (s > focusScore) { focusScore = s; focus = c; }
    }

    // objective assignment, capture roles first
    const effW = o.objectives.map((ob, i) =>
      (i === centreIdx && o.tick < centreOpens && o.objectives.length > 1) ? 0.15 : ob.weight);
    const assigned = new Array(o.objectives.length).fill(0);
    const roleRank = { apc: 0, scout: 1, mbt: 2, engineer: 3, missile: 4, artillery: 5, drone: 6 };
    const goalOf = new Map();
    const sorted = friends.slice().sort((a, b) => (roleRank[a.kind] ?? 9) - (roleRank[b.kind] ?? 9));
    for (const u of sorted) {
      let bi = -1, bs = -Infinity;
      o.objectives.forEach((ob, i) => {
        let s = effW[i] * 14 - dist(u.x, u.y, ob.x, ob.y) / FP * 0.22 - assigned[i] * 7;
        if (ob.owner === SIDE && ob.state === "held") s -= 9;
        if (ob.owner === 1 - SIDE) s += 5;
        if (ob.state === "contested") s += 6;
        if (u.kind === "apc") s += effW[i] * 4; // double capture belongs on heavy points
        if (s > bs) { bs = s; bi = i; }
      });
      goalOf.set(u.id, bi);
      if (bi >= 0 && u.kind !== "drone" && u.kind !== "artillery") assigned[bi]++;
    }

    const scoreDiff = (o.score[SIDE] - o.score[1 - SIDE]);
    const latePush = o.tick > 3000 && scoreDiff < -1200;

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const gi = goalOf.get(u.id) ?? -1;
      const objective = gi >= 0 ? o.objectives[gi] : null;
      const field = gi >= 0 ? fields[gi] : null;

      // nearest live contact for this unit
      let near = null, nearD = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < nearD) { nearD = d; near = c; }
      }
      // own target: focus if reachable, else nearest
      let target = null, targetD = Infinity;
      const gunRange = spec.gun && spec.gun.maxRange ? spec.gun.maxRange : 0;
      if (focus && dist(u.x, u.y, focus.x, focus.y) <= gunRange * 1.15) {
        target = focus; targetD = dist(u.x, u.y, focus.x, focus.y);
      } else if (near) { target = near; targetD = nearD; }
      // anti-air: scouts/APCs swat a close drone first
      if ((u.kind === "scout" || u.kind === "apc")) {
        for (const c of o.contacts) {
          if (c.kind === "drone" && dist(u.x, u.y, c.x, c.y) < gunRange) { target = c; targetD = dist(u.x, u.y, c.x, c.y); break; }
        }
      }

      // ---- movement decision ----
      let goalX = null, goalY = null, goalField = field, speed = 1, halt = false, reverseKite = false;

      // dodge incoming artillery
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < 4.2 * FP && u.kind !== "drone") { dodge = inc; break; }
      }

      const ammoOut = (u.kind === "artillery" || u.kind === "missile") && u.ammo === 0;
      const mbtDry = u.kind === "mbt" && u.ammo >= 0 && u.ammo <= 1 && !near;
      const badlyHurt = u.hp < u.maxHp * 0.2 && near && nearD < 20 * FP && u.kind !== "apc";

      if (dodge) {
        const away = angleTo(dodge.x, dodge.y, u.x, u.y) + 1024; // perpendicular-ish
        const rad = away / FULL * 2 * Math.PI;
        goalX = u.x + Math.cos(rad) * 6 * FP; goalY = u.y + Math.sin(rad) * 6 * FP;
        goalField = null;
      } else if (ammoOut || mbtDry || badlyHurt) {
        const s = MAP.spawns[SIDE];
        goalX = s[0] * FP + FP / 2; goalY = s[1] * FP + FP / 2;
        goalField = spawnField;
        if (dist(u.x, u.y, goalX, goalY) < 2.5 * FP) halt = true;
      } else if (u.kind === "drone") {
        // spotter orbit: hover off the objective / last contact, flee AA
        const anchor = focus || remembered[0] || objective;
        if (anchor) {
          const a = o.tick / 240 + u.id;
          const back = angleTo(anchor.x, anchor.y, MAP.spawns[SIDE][0] * FP, MAP.spawns[SIDE][1] * FP);
          const rad = back / FULL * 2 * Math.PI;
          goalX = anchor.x + Math.cos(rad) * 21 * FP + Math.cos(a) * 5 * FP;
          goalY = anchor.y + Math.sin(rad) * 21 * FP + Math.sin(a) * 5 * FP;
        }
        if (near && (near.kind === "scout" || near.kind === "apc") && nearD < 17 * FP) {
          goalX = u.x + (u.x - near.x) * 1.5; goalY = u.y + (u.y - near.y) * 1.5;
        }
        goalField = null;
      } else if (u.kind === "artillery") {
        // park in range of the assigned objective, back off if rushed
        if (near && nearD < 17 * FP) {
          const s = MAP.spawns[SIDE];
          goalX = s[0] * FP; goalY = s[1] * FP; goalField = spawnField;
        } else if (objective) {
          const dObj = dist(u.x, u.y, objective.x, objective.y) / FP;
          if (dObj > 46) { goalX = objective.x; goalY = objective.y; }
          else halt = true;
        }
      } else if (target && targetD < (IDEAL[u.kind]?.[1] ?? 14) * FP * 1.25 && o.tick > 60) {
        // engagement positioning
        const [lo, hi] = IDEAL[u.kind] || [8, 14];
        const insideObj = objective && dist(u.x, u.y, objective.x, objective.y) < objective.radius;
        if (targetD < lo * FP && u.kind !== "mbt") {
          reverseKite = true; // face the enemy, back away
        } else if (targetD > hi * FP && !insideObj) {
          goalX = target.x; goalY = target.y; goalField = null; speed = 0.85;
        } else {
          halt = true; // steady gun, no Season 3 move dispersion
        }
        // capture units keep rolling onto the point if not there yet
        if (!insideObj && objective && (u.kind === "apc" || u.kind === "scout") &&
            dist(u.x, u.y, objective.x, objective.y) > objective.radius &&
            targetD > 10 * FP && u.hp > u.maxHp * 0.45) {
          halt = false; reverseKite = false;
          goalX = objective.x; goalY = objective.y; goalField = field;
        }
      } else if (objective) {
        // travel to a slot inside the objective, spread by unit id
        const slotA = (u.id * 2.399) % (2 * Math.PI);
        const slotR = objective.radius * 0.42;
        goalX = objective.x + Math.cos(slotA) * slotR;
        goalY = objective.y + Math.sin(slotA) * slotR;
        if (dist(u.x, u.y, goalX, goalY) < 1.6 * FP) halt = true;
        if (latePush && objective.owner === SIDE) {
          const s = MAP.spawns[1 - SIDE];
          goalX = s[0] * FP; goalY = s[1] * FP; goalField = null; halt = false;
        }
      }

      // separation: don't stack hulls (friendly fire + blocked ticks)
      if (goalX !== null && !halt) {
        for (const f of friends) {
          if (f.id === u.id || f.kind === "drone") continue;
          const d = dist(u.x, u.y, f.x, f.y);
          if (d > 0 && d < 2.4 * FP) {
            goalX += (u.x - f.x) / d * 2 * FP;
            goalY += (u.y - f.y) / d * 2 * FP;
          }
        }
      }

      if (o.canMove) {
        const bo = backoffUntil.get(u.id) || 0;
        if (u.blocked && o.tick >= bo) backoffUntil.set(u.id, o.tick + 12);
        if (o.tick < (backoffUntil.get(u.id) || 0) && u.kind !== "drone") {
          order.throttle = -Math.round(FP * 0.65);
          order.steer = (u.id % 2 ? FP : -FP);
        } else if (reverseKite && target) {
          const want = angleTo(u.x, u.y, target.x, target.y);
          const d = angDiff(u.heading, want);
          order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
          order.throttle = passableAt(u.x - Math.cos(u.heading / FULL * 2 * Math.PI) * 1.8 * FP,
                                       u.y - Math.sin(u.heading / FULL * 2 * Math.PI) * 1.8 * FP)
            ? -Math.round(FP * 0.8) : 0;
        } else if (halt) {
          order.throttle = 0;
          // face the likely threat so front armor takes the hit
          const threat = target || remembered[0];
          if (threat && u.kind !== "drone") {
            const want = angleTo(u.x, u.y, threat.x, threat.y);
            const d = angDiff(u.heading, want);
            if (Math.abs(d) > 220) order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
          }
        } else if (goalX !== null) {
          setDrive(order, u, goalX, goalY, goalField, speed);
        }
      }

      // ---- weapons ----
      const leadPoint = (c, shellSpeed) => {
        const d = dist(u.x, u.y, c.x, c.y);
        const flight = shellSpeed > 0 ? d / shellSpeed : 0;
        const rad = c.heading / FULL * 2 * Math.PI;
        return [Math.round(c.x + Math.cos(rad) * c.speed * flight * 0.92),
                Math.round(c.y + Math.sin(rad) * c.speed * flight * 0.92)];
      };

      if (spec.gun && spec.gun.mode === "direct" && target) {
        const aim = leadPoint(target, spec.gun.shellSpeed);
        order.aimAt = aim;
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, aim[0], aim[1]))) <= spec.gun.aimTolerance * 0.75;
        const inRange = targetD <= spec.gun.maxRange * 0.99;
        const clear = target.kind === "drone" || laneClear(u, target.x, target.y);
        const laneSafe = !friendlyInLane(u, target.x, target.y, friends);
        const ammoOk = u.ammo === -1 || u.ammo > 3 || (u.ammo > 0 && (targetD < 20 * FP || target.hpFrac < FP / 2));
        if (u.reload === 0 && aimed && inRange && clear && laneSafe && ammoOk) order.fire = true;
      } else if (u.kind === "missile") {
        // lock the most valuable armored contact anyone can see
        let lock = null, ls = -Infinity;
        for (const c of o.contacts) {
          if (c.kind === "drone") continue;
          const s = (KIND_VALUE[c.kind] ?? 20) + c.hpFrac / FP * 30;
          if (s > ls) { ls = s; lock = c; }
        }
        if (lock) {
          order.target = lock.id;
          const d = dist(u.x, u.y, lock.x, lock.y);
          const need = spec.gun.lockTicks ?? 40;
          if (u.reload === 0 && u.ammo !== 0 && u.lockTarget === lock.id && u.lockTicks >= need &&
              d >= spec.gun.minRange && d <= spec.gun.maxRange) order.fire = true;
        }
      } else if (u.kind === "artillery" && u.reload === 0 && u.ammo !== 0) {
        // shoot remembered clusters / contested points, never near friends
        let bestAim = null, bestScore = 0;
        for (const m of remembered) {
          const age = o.tick - m.seenAt;
          const d = dist(u.x, u.y, m.x, m.y);
          if (d < spec.gun.minRange || d > spec.gun.maxRange) continue;
          const flight = 40 + d / FP;
          const rad = m.heading / FULL * 2 * Math.PI;
          const ax = m.x + Math.cos(rad) * m.speed * flight * 0.8;
          const ay = m.y + Math.sin(rad) * m.speed * flight * 0.8;
          let nearFriend = false;
          for (const f of friends) if (dist(f.x, f.y, ax, ay) < 4.5 * FP) { nearFriend = true; break; }
          if (nearFriend) continue;
          const s = (KIND_VALUE[m.kind] ?? 20) - age * 0.25;
          if (s > bestScore) { bestScore = s; bestAim = [Math.round(ax), Math.round(ay)]; }
        }
        if (bestAim) order.fire = bestAim;
      }
      // secondary MG (engineer / artillery self-defence)
      if (!order.fire && spec.secondary && near && nearD <= spec.secondary.maxRange && u.reload2 === 0) {
        if (u.kind === "engineer") {
          const facing = Math.abs(angDiff(u.heading, angleTo(u.x, u.y, near.x, near.y))) < 300;
          if (facing) order.fire = true;
        } else if (u.kind === "artillery") {
          order.aimAt = [near.x, near.y];
          order.fire = true;
        }
      }

      // ---- engineer abilities ----
      if (u.kind === "engineer" && u.charges) {
        if (u.charges.smoke > 0 && o.tick >= smokeReadyAt && near && nearD < 22 * FP &&
            friends.some(f => f.hp < f.maxHp * 0.75 && dist(f.x, f.y, u.x, u.y) < 9 * FP)) {
          order.ability = "smoke";
          smokeReadyAt = o.tick + 400;
        } else if (u.charges.mine > 0 && o.tick >= mineReadyAt && objective &&
                   dist(u.x, u.y, objective.x, objective.y) < objective.radius &&
                   remembered.some(m => dist(m.x, m.y, objective.x, objective.y) < 26 * FP)) {
          order.ability = "mine";
          mineReadyAt = o.tick + 300;
        }
      }

      orders.push(order);
    }

    const out = { units: orders };
    if (o.tick - lastSay >= 600 && o.tick > 0) {
      lastSay = o.tick;
      out.say = `PikavoltArmor: score ${o.score[SIDE]}-${o.score[1 - SIDE]}, holding the pack together`;
    }
    return out;
  },
};
