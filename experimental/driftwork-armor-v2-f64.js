// driftwork-armor-v1: Original Armor (Season 3 "Combined Arms") controller for battle.training
// Strategy:
//   - Squad: 3x MBT (high HP pool, 20 frontal armor, 135 dmg coordinated volley)
//   - Navigation: Dijkstra flow fields from every objective using h.rules.terrainSpeed[c] > 0
//     with road preference and soft clearance penalty near impassable tiles (buildings/water/ruins)
//   - Combat: Focus fire with velocity lead, line-of-sight ammo guard, frontal armor angling,
//     brief brake-to-stabilize when firing (eliminates moveDispersion), artillery dodge
//   - Formation: Ally separation to form firing lines and prevent bridge/alley deadlocks

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;
const ANG_TO_RAD = TWO_PI / FULL;
const RAD_TO_ANG = FULL / TWO_PI;

let rules = null;
let map = null;
let side = 0;
let W = 0, H = 0, N = 0;
let passableGrid = null;   // Uint8Array
let tileCost = null;       // Float32Array (ticks-equivalent traversal cost per tile)
let objFlows = [];         // Array of { x, y, tx, ty, nextDir: Int8Array, dist: Float32Array }
let centerTx = 64, centerTy = 64;
let memContacts = new Map(); // id -> { id, kind, x, y, vx, vy, heading, speed, hpFrac, tick }
let unstick = new Map();     // unitId -> { until, dir }
let lastSayTick = -100;

const DX8 = [1, 1, 0, -1, -1, -1, 0, 1];
const DY8 = [0, 1, 1, 1, 0, -1, -1, -1];
const STEP8 = [1, 1.4142, 1, 1.4142, 1, 1.4142, 1, 1.4142];
const DIR_ANG = [0, 512, 1024, 1536, 2048, 2560, 3072, 3584];

function dist(ax, ay, bx, by) {
  return Math.hypot(bx - ax, by - ay);
}
function angleTo(ax, ay, bx, by) {
  return Math.round(Math.atan2(by - ay, bx - ax) * RAD_TO_ANG) & (FULL - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > FULL / 2 ? d - FULL : d;
}
function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}
function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passableGrid[ty * W + tx] === 1;
}
function posPassable(x, y) {
  return tilePassable(Math.floor(x / FP), Math.floor(y / FP));
}
function tileHeight(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return 0;
  return map.heights ? map.heights[ty * W + tx] : 0;
}
function tileGround(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return 0;
  if (map.ground) return map.ground[ty * W + tx];
  return map.heights ? map.heights[ty * W + tx] : 0;
}

// Fast binary min-heap for Dijkstra flow field (runs in hello(), well within budget)
function computeFlow(goalTx, goalTy) {
  const distArr = new Float64Array(N);
  const nextArr = new Int8Array(N);
  distArr.fill(1e9);
  nextArr.fill(-1);

  const startTx = clamp(goalTx, 0, W - 1);
  const startTy = clamp(goalTy, 0, H - 1);
  const startIdx = startTy * W + startTx;
  distArr[startIdx] = 0;

  // Compact parallel arrays for binary heap
  const hIdx = new Int32Array(N * 2);
  const hVal = new Float64Array(N * 2);
  let hSize = 0;

  function push(idx, val) {
    if (hSize >= hIdx.length) return;
    let i = hSize++;
    hIdx[i] = idx;
    hVal[i] = val;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (hVal[p] <= hVal[i]) break;
      const ti = hIdx[p]; hIdx[p] = hIdx[i]; hIdx[i] = ti;
      const tv = hVal[p]; hVal[p] = hVal[i]; hVal[i] = tv;
      i = p;
    }
  }
  function pop() {
    const top = hIdx[0];
    const last = --hSize;
    if (last > 0) {
      hIdx[0] = hIdx[last];
      hVal[0] = hVal[last];
      let i = 0;
      while (true) {
        let s = i;
        const l = i * 2 + 1, r = l + 1;
        if (l < hSize && hVal[l] < hVal[s]) s = l;
        if (r < hSize && hVal[r] < hVal[s]) s = r;
        if (s === i) break;
        const ti = hIdx[s]; hIdx[s] = hIdx[i]; hIdx[i] = ti;
        const tv = hVal[s]; hVal[s] = hVal[i]; hVal[i] = tv;
        i = s;
      }
    }
    return top;
  }

  push(startIdx, 0);

  while (hSize > 0) {
    const cv = hVal[0];
    const cur = pop();
    const cd = distArr[cur];
    if (cv > cd + 1e-6) continue;
    const cx = cur % W;
    const cy = (cur - cx) / W;

    for (let d = 0; d < 8; d++) {
      const nx = cx + DX8[d];
      const ny = cy + DY8[d];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      if (passableGrid[ni] === 0) continue;
      // Prevent diagonal corner cutting through impassable walls/buildings
      if (d & 1) {
        if (passableGrid[cy * W + nx] === 0 || passableGrid[ny * W + cx] === 0) continue;
      }
      const nd = cd + STEP8[d] * tileCost[ni];
      if (nd + 1e-6 < distArr[ni]) {
        distArr[ni] = nd;
        // Direction from neighbor back toward cur
        nextArr[ni] = (d + 4) & 7;
        push(ni, nd);
      }
    }
  }
  return { tx: startTx, ty: startTy, dist: distArr, nextDir: nextArr };
}

function buildTerrainCache() {
  passableGrid = new Uint8Array(N);
  tileCost = new Float32Array(N);
  const ts = rules.terrainSpeed;

  for (let i = 0; i < N; i++) {
    const t = map.terrain[i];
    const sp = ts[t] ?? 0;
    if (sp > 0) {
      passableGrid[i] = 1;
      tileCost[i] = Math.max(0.45, (FP / Math.max(sp, 1000)) * 0.25);
    } else {
      passableGrid[i] = 0;
      tileCost[i] = 1e9;
    }
  }
  const baseCost = new Float32Array(tileCost);
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const i = y * W + x;
      if (passableGrid[i] === 0) continue;
      let pen = 0;
      for (let d = 0; d < 8; d++) {
        const nx = x + DX8[d], ny = y + DY8[d];
        if (nx < 0 || ny < 0 || nx >= W || ny >= H || passableGrid[ny * W + nx] === 0) {
          pen += (d & 1) ? 0.12 : 0.30;
        }
      }
      tileCost[i] = baseCost[i] + Math.min(pen, 1.0);
    }
  }
}

function hasClearShot(ax, ay, eyeH, bx, by) {
  const atx = clamp(Math.floor(ax / FP), 0, W - 1);
  const aty = clamp(Math.floor(ay / FP), 0, H - 1);
  const btx = clamp(Math.floor(bx / FP), 0, W - 1);
  const bty = clamp(Math.floor(by / FP), 0, H - 1);
  const h0 = tileGround(atx, aty) + eyeH;
  const h1 = tileGround(btx, bty) + 2;

  const dx = bx - ax, dy = by - ay;
  const dTiles = Math.hypot(dx, dy) / FP;
  const steps = Math.max(2, Math.min(48, Math.ceil(dTiles * 1.2)));
  let forestCount = 0;
  let lastForestTile = -1;

  for (let s = 1; s < steps; s++) {
    const t = s / steps;
    const tx = clamp(Math.floor((ax + dx * t) / FP), 0, W - 1);
    const ty = clamp(Math.floor((ay + dy * t) / FP), 0, H - 1);
    const idx = ty * W + tx;
    const rayH = h0 + (h1 - h0) * t;
    const terr = map.terrain[idx];
    // Class 6 (ruin) and class 8 (building) block shells strictly
    if (terr === 6 || terr === 8) return false;
    // Terrain height ridge blocks shell
    if (tileHeight(tx, ty) > rayH + 2) return false;
    // Forest slows/stops after rules.forestStopsShellsAfter tiles (~4 tiles)
    if (terr === 3 && idx !== lastForestTile) {
      lastForestTile = idx;
      forestCount++;
      if (forestCount >= (rules.forestStopsShellsAfter || 4) + 1) return false;
    }
  }
  return true;
}

function getFlowAngle(flow, ux, uy) {
  const tx = clamp(Math.floor(ux / FP), 0, W - 1);
  const ty = clamp(Math.floor(uy / FP), 0, H - 1);
  const idx = ty * W + tx;
  const d = flow.nextDir[idx];
  if (d >= 0) {
    // Aim at center of next tile 1-2 steps ahead along flow for smooth driving
    let ntx = tx + DX8[d], nty = ty + DY8[d];
    const ni = nty * W + ntx;
    if (ntx >= 0 && nty >= 0 && ntx < W && nty < H && flow.nextDir[ni] >= 0) {
      const d2 = flow.nextDir[ni];
      const tx2 = ntx + DX8[d2], ty2 = nty + DY8[d2];
      if (passableGrid[ty2 * W + tx2] === 1 && passableGrid[ty * W + tx2] === 1 && passableGrid[ty2 * W + tx] === 1) {
        ntx = tx2; nty = ty2;
      }
    }
    return angleTo(ux, uy, ntx * FP + FP / 2, nty * FP + FP / 2);
  }
  // Fallback: direct angle toward goal tile
  return angleTo(ux, uy, flow.tx * FP + FP / 2, flow.ty * FP + FP / 2);
}

function pickBestObjective(o, avgX, avgY) {
  const objs = o.objectives || [];
  if (objs.length === 0) return { flow: objFlows[0], obj: null };

  let bestScore = -1e9;
  let bestIdx = 0;
  for (let i = 0; i < objs.length; i++) {
    const ob = objs[i];
    const otx = Math.floor(ob.x / FP), oty = Math.floor(ob.y / FP);
    let fl = objFlows[0], bestFd = Infinity;
    for (let j = 0; j < objFlows.length; j++) {
      const fd = Math.abs(objFlows[j].tx - otx) + Math.abs(objFlows[j].ty - oty);
      if (fd < bestFd) { bestFd = fd; fl = objFlows[j]; }
    }
    const ctx = clamp(Math.floor(avgX / FP), 0, W - 1);
    const cty = clamp(Math.floor(avgY / FP), 0, H - 1);
    const travel = fl ? Math.min(200, fl.dist[cty * W + ctx]) : dist(avgX, avgY, ob.x, ob.y) / FP;

    const weHold = ob.owner === side && ob.state === "held";
    const contested = ob.state === "contested";
    const enemyHold = ob.owner !== null && ob.owner !== side;

    let urgency = weHold ? 0.25 : 1.0;
    if (contested) urgency = 1.6;
    else if (enemyHold) urgency = 1.4;

    const s = (ob.weight * urgency * 28) - travel * 0.45;
    if (s > bestScore) {
      bestScore = s;
      bestIdx = i;
    }
  }
  const bOb = objs[bestIdx];
  const btx = Math.floor(bOb.x / FP), bty = Math.floor(bOb.y / FP);
  let bFl = objFlows[0], bFd = Infinity;
  for (let j = 0; j < objFlows.length; j++) {
    const fd = Math.abs(objFlows[j].tx - btx) + Math.abs(objFlows[j].ty - bty);
    if (fd < bFd) { bFd = fd; bFl = objFlows[j]; }
  }
  return { flow: bFl, obj: bOb };
}

function targetPriority(c, refX, refY) {
  const sp = rules.units[c.kind];
  if (!sp || sp.air) return 0;
  const d = Math.max(FP * 2, dist(refX, refY, c.x, c.y)) / FP;
  let w = 1.0;
  if (c.kind === "missile") w = 2.15;
  else if (c.kind === "mbt") w = 1.75;
  else if (c.kind === "artillery") w = 1.55;
  else if (c.kind === "apc") w = 1.15;
  else if (c.kind === "scout") w = 1.0;
  else if (c.kind === "engineer") w = 0.85;
  const hpLeft = Math.max(0.05, (c.hpFrac ?? FP) / FP);
  // Strongly favor finishing wounded enemies to remove their DPS immediately
  const finishBonus = hpLeft <= 0.30 ? 2.15 : (hpLeft <= 0.55 ? 1.45 : (1.0 + (1.0 - hpLeft) * 0.5));
  return (w * finishBonus) / (0.35 + d * 0.08);
}

function predictAim(u, c, shellSpeed) {
  const d = dist(u.x, u.y, c.x, c.y);
  const t = shellSpeed > 0 ? Math.min(25, d / shellSpeed) : 0;
  const rad = c.heading * ANG_TO_RAD;
  const vx = Math.cos(rad) * c.speed;
  const vy = Math.sin(rad) * c.speed;
  const px = clamp(Math.round(c.x + vx * t), FP, (W - 1) * FP);
  const py = clamp(Math.round(c.y + vy * t), FP, (H - 1) * FP);
  return [px, py];
}

function friendlyNearPoint(units, meId, px, py, radius) {
  for (const a of units) {
    if (!a.alive || a.id === meId) continue;
    if (dist(a.x, a.y, px, py) < radius) return true;
  }
  return false;
}

function safeSteerHeading(u, desiredAng) {
  // Check 1.6 tiles ahead; if impassable, fan out choosing clearest route
  const probeDist = FP * 1.6;
  const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1536, -1536];
  for (const off of offsets) {
    const a = (desiredAng + off) & (FULL - 1);
    const rad = a * ANG_TO_RAD;
    const cx = Math.cos(rad), sy = Math.sin(rad);
    const px = -sy * FP * 0.35, py = cx * FP * 0.35;
    const x1 = u.x + cx * FP * 0.85, y1 = u.y + sy * FP * 0.85;
    const x2 = u.x + cx * probeDist, y2 = u.y + sy * probeDist;
    if (posPassable(x1, y1) && posPassable(x2, y2) && posPassable(x2 + px, y2 + py) && posPassable(x2 - px, y2 - py)) return a;
  }
  return desiredAng;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const wants = ["mbt", "mbt", "mbt"];
    const cost = wants.reduce((s, k) => s + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && wants.every(k => d.roster.includes(k))) return wants;
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    N = W * H;
    centerTx = Math.floor(W / 2);
    centerTy = Math.floor(H / 2);
    memContacts.clear();
    unstick.clear();
    lastSayTick = -100;

    buildTerrainCache();
    objFlows = [];
    const objs = (map.objectives && map.objectives.length) ? map.objectives : (h.objectives || []);
    if (objs.length > 0) {
      for (const ob of objs) {
        objFlows.push(computeFlow(Math.floor(ob.x / FP), Math.floor(ob.y / FP)));
      }
    } else {
      objFlows.push(computeFlow(centerTx, centerTy));
    }
  },

  tick(o) {
    const living = []; for (let i = 0; i < o.units.length; i++) if (o.units[i].alive) living.push(o.units[i]);
    if (living.length === 0) return { units: [] };

    // Update contact memory
    for (let i = 0; i < o.contacts.length; i++) {
      const c = o.contacts[i];
      const rad = c.heading * ANG_TO_RAD;
      let m = memContacts.get(c.id);
      if (!m) { m = { id: c.id, kind: c.kind, x: 0, y: 0, vx: 0, vy: 0, heading: 0, speed: 0, hpFrac: 0, tick: 0 }; memContacts.set(c.id, m); }
      m.x = c.x; m.y = c.y; m.heading = c.heading; m.speed = c.speed; m.hpFrac = c.hpFrac;
      m.vx = Math.cos(rad) * c.speed; m.vy = Math.sin(rad) * c.speed; m.tick = o.tick;
    }

    // Never run Dijkstra inside tick(): match runtime objectives strictly to precomputed flows from hello().

    // Compute squad centroid for cohesive wolfpack decisions
    let sumX = 0, sumY = 0;
    for (const u of living) { sumX += u.x; sumY += u.y; }
    const avgX = sumX / living.length;
    const avgY = sumY / living.length;

    const { flow: primaryFlow, obj: primaryObj } = pickBestObjective(o, avgX, avgY);

    // Choose squad focus-fire target among shootable/visible enemies
    const shootableContacts = []; for (let i = 0; i < o.contacts.length; i++) if (rules.units[o.contacts[i].kind]?.air !== true) shootableContacts.push(o.contacts[i]);
    let focusTarget = null;
    if (shootableContacts.length > 0) {
      let bestP = -1;
      for (const c of shootableContacts) {
        const p = targetPriority(c, avgX, avgY);
        if (p > bestP) { bestP = p; focusTarget = c; }
      }
    }

    // Check if we already hold a strong majority of objective weight
    let myWeight = 0, totalWeight = 0;
    for (const ob of (o.objectives || [])) {
      totalWeight += ob.weight;
      if (ob.owner === side && ob.state === "held") myWeight += ob.weight;
    }
    const holdingMajority = totalWeight > 0 && myWeight > totalWeight * 0.5;

    const orders = [];
    let sayMsg = null;

    for (let ui = 0; ui < living.length; ui++) {
      const u = living[ui];
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // 1. Target selection for this unit (prefer squad focus target if in range & clear shot)
      let myTarget = null;
      let myAim = null;
      let myDist = Infinity;
      let canSeeClear = false;

      if (spec.gun.mode === "direct" && u.ammo !== 0) {
        let bestScore = -1;
        for (const c of shootableContacts) {
          const d = dist(u.x, u.y, c.x, c.y);
          if (d > spec.gun.maxRange * 1.15) continue;
          const aim = predictAim(u, c, spec.gun.shellSpeed);
          const clear = hasClearShot(u.x, u.y, spec.eyeHeight, aim[0], aim[1]);
          let sc = targetPriority(c, u.x, u.y);
          if (focusTarget && c.id === focusTarget.id) sc *= 1.45;
          if (clear) sc *= 2.0;
          if (d <= spec.gun.maxRange) sc *= 1.3;
          if (sc > bestScore) {
            bestScore = sc;
            myTarget = c;
            myAim = aim;
            myDist = d;
            canSeeClear = clear;
          }
        }
        // Always aim at nearest enemy even if slightly beyond range to pre-slew turret
        if (!myTarget && shootableContacts.length > 0) {
          let nd = Infinity;
          for (const c of shootableContacts) {
            const d = dist(u.x, u.y, c.x, c.y);
            if (d < nd) { nd = d; myTarget = c; myDist = d; myAim = [c.x, c.y]; }
          }
        }
      }

      // 2. Turret & Fire
      if (myTarget && myAim) {
        order.aimAt = myAim;
        const aimAng = angleTo(u.x, u.y, myAim[0], myAim[1]);
        const err = Math.abs(angDiff(u.turret, aimAng));
        const noFriendlySplash = !spec.gun.splash || !friendlyNearPoint(living, u.id, myAim[0], myAim[1], spec.gun.splash * 0.9);
        if (
          u.reload === 0 &&
          myDist <= spec.gun.maxRange * 0.99 &&
          err <= spec.gun.aimTolerance &&
          canSeeClear &&
          noFriendlySplash &&
          (u.ammo === -1 || u.ammo > 0)
        ) {
          order.fire = true;
        }
      }

      // 3. Movement
      if (o.canMove) {
        // Priority 3a: Dodge incoming enemy artillery!
        let dodgeAng = null;
        for (const inc of (o.incoming || [])) {
          const dInc = dist(u.x, u.y, inc.x, inc.y);
          if (dInc < FP * 4.2 && inc.ticks <= 55) {
            dodgeAng = angleTo(inc.x, inc.y, u.x, u.y);
            break;
          }
        }

        // Priority 3b: Unstick state when blocked
        let ust = unstick.get(u.id);
        if (u.blocked) {
          const dir = ust && ust.until > o.tick ? ust.dir : ((u.id + o.tick) & 1 ? 1 : -1);
          unstick.set(u.id, { until: o.tick + 16, dir });
          ust = unstick.get(u.id);
        }

        if (ust && ust.until > o.tick) {
          order.throttle = -FP;
          order.steer = ust.dir * FP;
        } else if (dodgeAng !== null) {
          const want = safeSteerHeading(u, dodgeAng);
          const d = angDiff(u.heading, want);
          order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
          order.throttle = Math.abs(d) > 768 ? -FP : FP;
        } else {
          // Determine navigation goal angle
          let wantAng = null;
          let wantThrottle = FP;

          // Check if we are in combat with a clear shot
          if (myTarget && myDist <= spec.gun.maxRange * 0.92 && canSeeClear && u.ammo !== 0) {
            // Angle FRONTAL ARMOR directly toward nearest visible threat (20 armor vs 10 side vs 4 rear!)
            const threatAng = angleTo(u.x, u.y, myTarget.x, myTarget.y);
            const hullErr = angDiff(u.heading, threatAng);
            wantAng = threatAng;

            // Optimal standoff: ~14-22 tiles (safe from scout rush, well inside MBT range)
            const targetDistTiles = myDist / FP;
            const stabilizing = u.reload <= 14 && Math.abs(angDiff(u.turret, threatAng)) <= 220;

            if (stabilizing && targetDistTiles >= 6 && targetDistTiles <= 28) {
              // Brake smoothly to zero moveDispersion right before firing!
              wantThrottle = 0;
            } else if (targetDistTiles < 11) {
              // Reverse while keeping frontal armor toward enemy (only if rear is clear)
              const rRad = ((u.heading + 2048) & (FULL - 1)) * ANG_TO_RAD;
              wantThrottle = posPassable(u.x + Math.cos(rRad) * FP * 1.15, u.y + Math.sin(rRad) * FP * 1.15) ? -Math.round(FP * 0.75) : 0;
            } else if (targetDistTiles > 22 && !holdingMajority) {
              // Close distance while keeping front angled
              wantThrottle = Math.abs(hullErr) > 350 ? Math.round(FP * 0.25) : Math.round(FP * 0.75);
            } else {
              // Hold angle & face enemy
              wantThrottle = 0;
            }
          } else {
            // Advance toward best objective using Dijkstra flow field
            if (primaryFlow) {
              // Spread lateral slots slightly if standing right on an already-owned objective
              const dObj = primaryObj ? dist(u.x, u.y, primaryObj.x, primaryObj.y) / FP : 99;
              if (primaryObj && dObj < 3.0 && primaryObj.owner === side) {
                // Hold defensive posture facing enemy side / last seen contact
                let faceAng = side === 0 ? 0 : 2048;
                if (myTarget) faceAng = angleTo(u.x, u.y, myTarget.x, myTarget.y);
                else {
                  // Face closest remembered contact
                  let bestT = -1, bestC = null;
                  for (const mc of memContacts.values()) {
                    if (o.tick - mc.tick < 600 && mc.tick > bestT) { bestT = mc.tick; bestC = mc; }
                  }
                  if (bestC) faceAng = angleTo(u.x, u.y, bestC.x, bestC.y);
                }
                wantAng = faceAng;
                wantThrottle = 0;
              } else {
                wantAng = getFlowAngle(primaryFlow, u.x, u.y);
              }
            } else {
              wantAng = angleTo(u.x, u.y, centerTx * FP, centerTy * FP);
            }

            // If we have a visible enemy that is out of LOS, nudge toward it to get an angle
            if (myTarget && !canSeeClear && myDist < spec.gun.maxRange * 1.1 && !holdingMajority) {
              const directAng = angleTo(u.x, u.y, myTarget.x, myTarget.y);
              // Blend slightly only when safe
              if (posPassable(u.x + Math.cos(directAng * ANG_TO_RAD) * FP * 1.5, u.y + Math.sin(directAng * ANG_TO_RAD) * FP * 1.5)) {
                wantAng = directAng;
              }
            }
          }

          // Gentle ally separation when moving to avoid friendly collisions / bridge jams
          if (wantThrottle > 0) {
            let pushX = 0, pushY = 0;
            for (const a of living) {
              if (a.id === u.id) continue;
              const ad = dist(u.x, u.y, a.x, a.y);
              if (ad > 0 && ad < FP * 2.8) {
                const w = (FP * 2.8 - ad) / (FP * 2.8);
                pushX += ((u.x - a.x) / ad) * w;
                pushY += ((u.y - a.y) / ad) * w;
              }
            }
            if (pushX !== 0 || pushY !== 0) {
              const wx = Math.cos(wantAng * ANG_TO_RAD) + pushX * 0.85;
              const wy = Math.sin(wantAng * ANG_TO_RAD) + pushY * 0.85;
              wantAng = Math.round(Math.atan2(wy, wx) * RAD_TO_ANG) & (FULL - 1);
            }
            wantAng = safeSteerHeading(u, wantAng);
          }

          const dAng = angDiff(u.heading, wantAng);
          order.steer = clamp(Math.round((dAng / spec.turnRate) * FP), -FP, FP);
          if (wantThrottle > 0 && Math.abs(dAng) > 680) {
            order.throttle = Math.round(FP * 0.25);
          } else {
            order.throttle = wantThrottle;
          }
        }
      }

      orders.push(order);
    }

    if (o.tick - lastSayTick >= 400 && focusTarget) {
      lastSayTick = o.tick;
      sayMsg = `v2 focus ${focusTarget.kind} (${living.length} alive)`;
    }

    return sayMsg ? { units: orders, say: sayMsg } : { units: orders };
  },
};
