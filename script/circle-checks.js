// Independent sanity checks for true-circle collision / query behaviour.
// Run with: node script/circle-checks.js
const Bodies = require('../src/factory/Bodies');
const Collision = require('../src/collision/Collision');
const Query = require('../src/collision/Query');

let failures = 0;
function check(name, actual, expected, eps) {
    eps = eps || 1e-9;
    const ok = typeof expected === 'number'
        ? Math.abs(actual - expected) <= eps
        : actual === expected;
    if (!ok) {
        failures += 1;
        console.log('FAIL', name, 'actual=', actual, 'expected=', expected);
    } else {
        console.log('ok  ', name, actual);
    }
}

// ---- circle-circle ----
let a = Bodies.circle(0, 0, 10);
let b = Bodies.circle(16, 0, 10);
let col = Collision.collides(a, b);
check('cc depth d=16', col.depth, 4);
check('cc normal x', col.normal.x, 1);
check('cc normal y', col.normal.y, 0);

// tangent externally -> no collision (only true overlap reports depth)
let tangent = Bodies.circle(20, 0, 10);
check('cc tangent null', Collision.collides(a, tangent), null);

// separated -> null
let far = Bodies.circle(22, 0, 10);
check('cc separated null', Collision.collides(a, far), null);

// vertical arrangement normal points straight up
let up = Bodies.circle(0, 16, 10);
let colUp = Collision.collides(a, up);
check('cc vertical depth', colUp.depth, 4);
check('cc vertical nx', colUp.normal.x, 0);
check('cc vertical ny', colUp.normal.y, 1);

// the record reorders bodies by id, so the normal always points from the
// lower id body (a) towards the higher id body (b), i.e. +x here
let reversed = Collision.collides(b, a);
check('cc reversed nx', reversed.normal.x, 1);

// large circles r=30, d=50
let bigA = Bodies.circle(0, 0, 30);
let bigB = Bodies.circle(50, 0, 30);
check('cc big depth', Collision.collides(bigA, bigB).depth, 10);

// ---- circle vs rectangle ----
const plate = Bodies.rectangle(0, 0, 10, 10);
const side = Bodies.circle(12, 0, 10);
check('cp side depth', Collision.collides(plate, side).depth, 3);
check('cp side nx', Math.abs(Collision.collides(plate, side).normal.x), 1);
check('cp side ny', Math.abs(Collision.collides(plate, side).normal.y), 0);

const over = Bodies.circle(0, 12, 10);
check('cp top depth', Collision.collides(plate, over).depth, 3);
check('cp top nx', Math.abs(Collision.collides(plate, over).normal.x), 0);
check('cp top ny', Math.abs(Collision.collides(plate, over).normal.y), 1);

const diag = Bodies.circle(8, 8, 6);
const cornerCol = Collision.collides(plate, diag);
check('cp corner depth', cornerCol.depth, 1.7573593128807143);
check('cp corner nx', Math.abs(cornerCol.normal.x), Math.SQRT1_2);
check('cp corner ny', Math.abs(cornerCol.normal.y), Math.SQRT1_2);

// rotated rectangle (45deg) vs circle hitting its corner region
const rotated = Bodies.rectangle(0, 0, 10, 10, { angle: Math.PI / 4 });
const rSide = Bodies.circle(12, 0, 10);
const rotCol = Collision.collides(rotated, rSide);
// half diagonal of the 10x10 square is ~7.071, depth = 10 - (12 - 7.071)
check('cp rotated depth', rotCol.depth, 10 - (12 - Math.SQRT2 * 5));
// circle faces the square's corner, so the separating axis is the vertex axis along x
check('cp rotated nx', Math.abs(rotCol.normal.x), 1);
check('cp rotated ny', Math.abs(rotCol.normal.y), 0, 1e-9);

// circle centre inside the rotated square's edge Voronoi region: edge normal (diagonal) wins
const rotEdge = Bodies.rectangle(0, 0, 10, 10, { angle: Math.PI / 4 });
const rEdge = Bodies.circle(6, 0, 10);
const rotEdgeCol = Collision.collides(rotEdge, rEdge);
check('cp rotated edge normal diag', Math.abs(rotEdgeCol.normal.x), Math.SQRT1_2, 1e-6);
check('cp rotated edge unit normal', Math.hypot(rotEdgeCol.normal.x, rotEdgeCol.normal.y), 1);

// circle fully clear of rectangle -> null
const clear = Bodies.circle(20, 20, 2);
check('cp separated null', Collision.collides(plate, clear), null);

// circle tangent to rectangle edge -> null (no true overlap)
const edgeTouch = Bodies.circle(15, 0, 10);
check('cp edge tangent null', Collision.collides(plate, edgeTouch), null);

// circle centre inside the rectangle -> collision with positive depth
const inside = Bodies.circle(0, 0, 4);
const insideCol = Collision.collides(plate, inside);
check('cp inside depth', insideCol.depth > 0, true);
check('cp inside unit normal', Math.hypot(insideCol.normal.x, insideCol.normal.y), 1);

// ---- point queries ----
const washer = Bodies.circle(0, 0, 10);
check('point centre', Query.point([washer], { x: 0, y: 0 }).length, 1);
check('point rim', Query.point([washer], { x: 10, y: 0 }).length, 1);
check('point rim diagonal', Query.point([washer], { x: Math.SQRT1_2 * 10, y: Math.SQRT1_2 * 10 }).length, 1);
check('point outside', Query.point([washer], { x: 10.001, y: 0 }).length, 0);
const off = Bodies.circle(100, 250, 1);
check('point offset centre', Query.point([off], { x: 100, y: 250 }).length, 1);
check('point offset rim', Query.point([off], { x: 101, y: 250 }).length, 1);
check('point offset outside', Query.point([off], { x: 101.001, y: 250 }).length, 0);

// polygon (token) keeps polygon point semantics
const token = Bodies.polygon(0, 0, 10, 10);
check('point polygon outside', Query.point([token], { x: 9.8, y: 0 }).length, 0);
check('point polygon inside', Query.point([token], { x: 0, y: 0 }).length, 1);

// ---- bounds ----
check('bounds min x', washer.bounds.min.x, -10);
check('bounds max x', washer.bounds.max.x, 10);
check('bounds min y', washer.bounds.min.y, -10);
check('bounds max y', washer.bounds.max.y, 10);
check('bounds off min', off.bounds.min.x, 99);
check('bounds off max', off.bounds.max.x, 101);

// bounds move with the body
const moved = Bodies.circle(5, 7, 3);
check('bounds moved minx', moved.bounds.min.x, 2);
check('bounds moved maxy', moved.bounds.max.y, 10);

// ---- compound bodies with circle parts ----
const Body = require('../src/body/Body');
const compoundPart1 = Bodies.rectangle(0, 0, 10, 10);
const compoundPart2 = Bodies.circle(15, 0, 5);
const compound = Body.create({ parts: [compoundPart1, compoundPart2] });
check('compound parent bounds cover circle rim', compound.bounds.max.x, 20);
check('compound point in circle part', Query.point([compound], { x: 15, y: 0 }).length, 1);
check('compound point on circle rim', Query.point([compound], { x: 20, y: 0 }).length, 1);
check('compound point outside', Query.point([compound], { x: 20.1, y: 0 }).length, 0);
check('compound point in rect part', Query.point([compound], { x: 0, y: 0 }).length, 1);
// a circle part inside a compound body still collides with exact circle geometry
const compoundHit = Collision.collides(compoundPart2, Bodies.circle(24, 0, 5));
check('compound circle part depth', compoundHit.depth, 1);

// ---- scaling ----
const scaled = Bodies.circle(0, 0, 10);
Body.scale(scaled, 2, 2);
check('scaled circle radius', scaled.circleRadius, 20);
check('scaled circle bounds max', scaled.bounds.max.x, 20);
const squashed = Bodies.circle(0, 0, 10);
Body.scale(squashed, 2, 1);
check('non-uniform scale drops circle', squashed.circleRadius === null, true);

if (failures) {
    console.log('\n' + failures + ' check(s) failed');
    process.exit(1);
}
console.log('\nall checks passed');
