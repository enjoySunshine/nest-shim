const Bodies = require('../src/factory/Bodies');
const Collision = require('../src/collision/Collision');
const Query = require('../src/collision/Query');

function hit(body, x, y) {
  return Query.point([body], { x: x, y: y }).length ? 1 : 0;
}

function flattest(body) {
  const v = body.vertices;
  const cx = body.position.x;
  const cy = body.position.y;
  let best = null;
  for (let i = 0; i < v.length; i += 1) {
    const a = v[i];
    const b = v[(i + 1) % v.length];
    const mx = (a.x + b.x) / 2 - cx;
    const my = (a.y + b.y) / 2 - cy;
    const r = Math.hypot(mx, my);
    if (!best || r < best.r) best = { mx: mx, my: my, r: r };
  }
  return best;
}

function farthest(body) {
  const cx = body.position.x;
  const cy = body.position.y;
  let best = null;
  for (let i = 0; i < body.vertices.length; i += 1) {
    const p = body.vertices[i];
    const mx = p.x - cx;
    const my = p.y - cy;
    const r = Math.hypot(mx, my);
    if (!best || r > best.r) best = { mx: mx, my: my, r: r };
  }
  return best;
}

function unit(dx, dy) {
  const r = Math.hypot(dx, dy);
  return { x: dx / r, y: dy / r };
}

function bounds(body) {
  const b = body.bounds;
  return [b.min.x, b.min.y, b.max.x, b.max.y].map((n) => n.toFixed(6)).join(' ');
}

function press(a, b) {
  const col = Collision.collides(a, b);
  if (!col) return '0';
  const ax = Math.abs(col.normal.x).toFixed(3);
  const ay = Math.abs(col.normal.y).toFixed(3);
  return col.depth.toFixed(6) + ' ' + ax + ',' + ay;
}

function presence(a, b) {
  const col = Collision.collides(a, b);
  if (!col) return '0';
  return col.depth.toFixed(6);
}

const washer = Bodies.circle(0, 0, 10);
const flat = flattest(washer);
const far = farthest(washer);
const fu = unit(flat.mx, flat.my);
const vu = unit(far.mx, far.my);
const rimX = washer.position.x + fu.x * washer.circleRadius;
const rimY = washer.position.y + fu.y * washer.circleRadius;
const rimD = Math.hypot(rimX - washer.position.x, rimY - washer.position.y);
const outX = washer.position.x + vu.x * (washer.circleRadius + 0.2);
const outY = washer.position.y + vu.y * (washer.circleRadius + 0.2);
const outD = Math.hypot(outX - washer.position.x, outY - washer.position.y);

console.log('rim', rimX.toFixed(6), rimY.toFixed(6), rimD.toFixed(6), hit(washer, rimX, rimY));
console.log('out', outX.toFixed(6), outY.toFixed(6), outD.toFixed(6), hit(washer, outX, outY));
console.log('tray', bounds(washer));

const left = Bodies.circle(0, 0, 10);
const right = Bodies.circle(16, 0, 10);
console.log('pressx', press(left, right));
const low = Bodies.circle(0, 0, 10);
const high = Bodies.circle(0, 16, 10);
console.log('pressy', press(low, high));

const plate = Bodies.rectangle(0, 0, 10, 10);
const side = Bodies.circle(12, 0, 10);
console.log('platex', press(plate, side));
const over = Bodies.circle(0, 12, 10);
console.log('platey', press(plate, over));
const diag = Bodies.circle(8, 8, 6);
console.log('corner', press(plate, diag));

const bigA = Bodies.circle(0, 0, 30);
const bigB = Bodies.circle(50, 0, 30);
console.log('wide', press(bigA, bigB));
console.log('tray30', bounds(bigA));

const token = Bodies.polygon(0, 0, 10, 10);
const tokenFlat = flattest(token);
const tokenFar = farthest(token);
const tu = unit(tokenFlat.mx, tokenFlat.my);
const tokenR = tokenFar.r;
const tokenX = token.position.x + tu.x * tokenR;
const tokenY = token.position.y + tu.y * tokenR;
console.log('token', hit(token, tokenX, tokenY));

const blockA = Bodies.rectangle(0, 0, 10, 10);
const blockB = Bodies.rectangle(8, 0, 10, 10);
console.log('block', presence(blockA, blockB));

const touchA = Bodies.circle(0, 0, 10);
const touchB = Bodies.circle(20, 0, 10);
console.log('touch', presence(touchA, touchB));
const missB = Bodies.circle(22, 0, 10);
console.log('miss', presence(touchA, missB));
const nearB = Bodies.circle(19, 0, 10);
console.log('near', press(touchA, nearB));

const pin = Bodies.circle(100, 250, 1);
console.log('pin', bounds(pin));
