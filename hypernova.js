// hypernova v2: BFS pathfinding around impassable terrain, hold objectives,
// lead targets, MBTs ignore drones (antiAir:false), scouts kite.
const FP = 65536;
const FULL = 4096;
let rules, map, side, hill, fields = [], objectives0 = [];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function passTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return false;
  return (rules.terrainSpeed[map.terrain[ty * map.width + tx]] ?? 0) > 0;
}
function passable(x, y) { return passTile(Math.floor(x / FP), Math.floor(y / FP)); }

// BFS distance field (in tiles) from a goal tile over passable tiles.
function makeField(gx, gy) {
  const W = map.width, H = map.height;
  const field = new Int32Array(W * H).fill(-1);
  let sx = Math.max(0, Math.min(W - 1, Math.floor(gx / FP)));
  let sy = Math.max(0, Math.min(H - 1, Math.floor(gy / FP)));
  if (!passTile(sx, sy)) {
    outer: for (let r = 1; r < 12; r++)
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
        if (passTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const q = [sy * W + sx]; field[sy * W + sx] = 0;
  for (let head = 0; head < q.length; head++) {
    const cur = q[head], cx = cur % W, cy = (cur / W) | 0, d = field[cur] + 1;
    if (cx > 0 && field[cur - 1] < 0 && passTile(cx - 1, cy)) { field[cur - 1] = d; q.push(cur - 1); }
    if (cx < W - 1 && field[cur + 1] < 0 && passTile(cx + 1, cy)) { field[cur + 1] = d; q.push(cur + 1); }
    if (cy > 0 && field[cur - W] < 0 && passTile(cx, cy - 1)) { field[cur - W] = d; q.push(cur - W); }
    if (cy < H - 1 && field[cur + W] < 0 && passTile(cx, cy + 1)) { field[cur + W] = d; q.push(cur + W); }
  }
  return field;
}
function fieldAt(field, x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return 1e9;
  const v = field[ty * map.width + tx];
  return v < 0 ? 1e9 : v;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    hill = [Math.floor(map.width / 2) * FP + FP / 2, Math.floor(map.height / 2) * FP + FP / 2];
    objectives0 = h.objectives || [];
    fields = objectives0.map(o => makeField(o.x, o.y));
    if (!fields.length) fields = [makeField(hill[0], hill[1])];
  },
  tick(o) {
    const units = [];
    const objs = o.objectives && o.objectives.length ? o.objectives : objectives0;
    // assign: heaviest unheld objective is main effort; scouts take nearest unheld
    let ui = 0;
    for (const u of o.units) {
      if (!u.alive) continue;
      ui++;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const isScout = u.kind === "scout";

      // target: weakest in-range ground contact (MBT cannot hit air); scouts prefer drones in range
      let target = null, best = Infinity, bestScore = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        const air = c.kind === "drone";
        if (air && spec.gun && spec.gun.antiAir === false) continue;
        const inRange = spec.gun && d <= spec.gun.maxRange;
        let score = inRange ? (c.hpFrac ?? FP) : FP + d;
        if (air && isScout && inRange) score -= FP; // shoot drones down first
        if (score < bestScore) { bestScore = score; best = d; target = c; }
      }

      // pick objective index
      let oi = -1, oScore = -Infinity;
      for (let i = 0; i < objs.length; i++) {
        const ob = objs[i];
        if (ob.owner === side && ob.state === "held") continue;
        const fd = fields[i] ? fieldAt(fields[i], u.x, u.y) : dist(u.x, u.y, ob.x, ob.y) / FP;
        // scouts value proximity (fast capture), MBTs value weight
        const s = isScout ? ob.weight / (1 + fd) : (ob.weight * 14) / (14 + fd);
        if (s > oScore) { oScore = s; oi = i; }
      }
      let goal = null, goalField = null, inside = false;
      if (oi >= 0) {
        const ob = objs[oi];
        // spread inside the capture radius so hulls don't stack / block fire lanes
        const ang = (ui * 2.399963); // golden angle
        const rr = Math.min((ob.radius || 4 * FP) * 0.45, 3 * FP);
        goal = [Math.round(ob.x + Math.cos(ang) * rr), Math.round(ob.y + Math.sin(ang) * rr)];
        goalField = fields[oi];
        inside = dist(u.x, u.y, ob.x, ob.y) <= (ob.radius || 4 * FP) * 0.9;
      } else if (objs.length) {
        // all held: stay on the heaviest held objective and defend it
        let bi = 0; for (let i = 1; i < objs.length; i++) if (objs[i].weight > objs[bi].weight) bi = i;
        const ob = objs[bi];
        const ang = ui * 2.399963, rr = Math.min((ob.radius || 4 * FP) * 0.45, 3 * FP);
        goal = [Math.round(ob.x + Math.cos(ang) * rr), Math.round(ob.y + Math.sin(ang) * rr)];
        goalField = fields[bi];
        inside = dist(u.x, u.y, ob.x, ob.y) <= (ob.radius || 4 * FP) * 0.9;
      } else { goal = hill; goalField = fields[0]; }

      const inFight = target && spec.gun && best <= spec.gun.maxRange;
      // scout kiting: too close to a ground enemy -> fall back toward goal side
      let flee = null;
      if (isScout && target && target.kind !== "drone" && best < 9 * FP)
        flee = [u.x * 2 - target.x, u.y * 2 - target.y];

      if (o.canMove && (flee || (goal && !inside))) {
        const dest = flee || goal;
        let want = angleTo(u.x, u.y, dest[0], dest[1]);
        if (!flee && goalField) {
          // follow BFS gradient: sample headings, prefer lowest field value
          let bestH = want, bestV = Infinity;
          for (let k = 0; k < 16; k++) {
            const a = (want + k * 256) & (FULL - 1); // fan around wanted, full circle via k steps of 1/16 turn offset order below
            const off = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1280, -1280, 1536, -1536, 1792, -1792, 2048][k];
            const aa = (want + off) & (FULL - 1);
            const rad = (aa / FULL) * 2 * Math.PI;
            const px = u.x + Math.cos(rad) * FP * 2.2, py = u.y + Math.sin(rad) * FP * 2.2;
            if (!passable(px, py) || !passable(u.x + Math.cos(rad) * FP * 1.1, u.y + Math.sin(rad) * FP * 1.1)) continue;
            const v = fieldAt(goalField, px, py) + Math.abs(off) / 4096;
            if (v < bestV) { bestV = v; bestH = aa; }
          }
          want = bestH;
        } else {
          const offsets = [0, 341, -341, 683, -683, 1024, -1024];
          for (const off of offsets) {
            const a = (want + off) & (FULL - 1), rad = (a / FULL) * 2 * Math.PI;
            if (passable(u.x + Math.cos(rad) * FP * 1.5, u.y + Math.sin(rad) * FP * 1.5)) { want = a; break; }
          }
        }
        const d = angDiff(u.heading, want);
        order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP)));
        order.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.25) : FP;
        if (u.blocked) { order.throttle = -FP; order.steer = FP; }
        // halt for the shot itself: no movement dispersion when gun is ready and aimed
        if (inFight && u.reload === 0 && !flee) order.throttle = 0;
      }

      if (target && spec.gun) {
        // lead the target by shell flight time
        let tx = target.x, ty = target.y;
        if (spec.gun.mode === "direct" && spec.gun.shellSpeed > 0 && target.speed) {
          const flight = best / spec.gun.shellSpeed; // ticks
          const rad = (target.heading / FULL) * 2 * Math.PI;
          tx = Math.round(tx + Math.cos(rad) * target.speed * flight * 0.9);
          ty = Math.round(ty + Math.sin(rad) * target.speed * flight * 0.9);
        }
        if (spec.gun.mode === "none") {
          if (spec.secondary && u.reload2 === 0 && best <= spec.secondary.maxRange) order.fire = true;
        } else if (spec.gun.mode === "direct") {
          order.aimAt = [tx, ty];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, tx, ty))) <= spec.gun.aimTolerance;
          if (u.reload === 0 && aimed && best <= spec.gun.maxRange) order.fire = true;
        } else if (u.reload === 0 && best >= spec.gun.minRange && best <= spec.gun.maxRange) {
          order.fire = [tx, ty];
        }
      }
      units.push(order);
    }
    return { units };
  },
};
