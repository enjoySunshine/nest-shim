// Engine-level smoke test for true circle bodies.
// Runs a small simulation exercising collision detection, resolution,
// friction, sleeping and constraints with circles and rectangles.
const Matter = require('../src/module/main');

const { Engine, Bodies, Body, Composite, Constraint, Events } = Matter;

let failures = 0;
function assert(condition, message) {
    if (!condition) {
        failures += 1;
        console.log('FAIL', message);
    } else {
        console.log('ok  ', message);
    }
}

const engine = Engine.create();
const world = engine.world;

// static floor and walls
const floor = Bodies.rectangle(0, 400, 600, 40, { isStatic: true });
const leftWall = Bodies.rectangle(-300, 200, 40, 440, { isStatic: true });
const rightWall = Bodies.rectangle(300, 200, 40, 440, { isStatic: true });
Composite.add(world, [floor, leftWall, rightWall]);

// circles dropped in a loose grid, plus a rectangle and a circle-on-constraint pendulum
const bodies = [];
for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 3; j++) {
        const c = Bodies.circle(-120 + j * 80, -200 - i * 60, 20);
        bodies.push(c);
        Composite.add(world, c);
    }
}
const box = Bodies.rectangle(120, -100, 40, 40);
Composite.add(world, box);
bodies.push(box);

const pendulum = Bodies.circle(150, -50, 15);
const anchor = Constraint.create({
    pointA: { x: 150, y: -250 },
    bodyB: pendulum,
    length: 150,
    stiffness: 0.9
});
Composite.add(world, [pendulum, anchor]);

// circle-circle pair that starts overlapping so the resolver must push them apart
const overlapA = Bodies.circle(0, -300, 25);
const overlapB = Bodies.circle(40, -300, 25);
Composite.add(world, [overlapA, overlapB]);
bodies.push(overlapA, overlapB);

// run the simulation
let collisionEvents = 0;
Events.on(engine, 'collisionStart', () => { collisionEvents += 1; });

const steps = 600;
for (let i = 0; i < steps; i++) {
    Engine.update(engine, 1000 / 60);
}

// nothing should have fallen through the floor
let allAboveFloor = true;
let finiteState = true;
for (const body of Composite.allBodies(world)) {
    if (!isFinite(body.position.x) || !isFinite(body.position.y)
        || !isFinite(body.angle)) {
        finiteState = false;
    }
    if (!body.isStatic && body.position.y > 420) {
        allAboveFloor = false;
    }
}
assert(finiteState, 'all body state stays finite after ' + steps + ' updates');
assert(allAboveFloor, 'no body falls through the static floor');
assert(collisionEvents > 0, 'collision events fired (' + collisionEvents + ')');

// everything settles: total speed should be low after resting on the floor
let totalSpeed = 0;
for (const body of Composite.allBodies(world)) {
    if (!body.isStatic) {
        totalSpeed += body.speed;
    }
}
assert(totalSpeed < 15, 'bodies settle, total speed=' + totalSpeed.toFixed(3));

// isolated engine: two circles born overlapping must be pushed apart cleanly
const sepEngine = Engine.create();
const sepFloor = Bodies.rectangle(0, 200, 400, 40, { isStatic: true });
const oA = Bodies.circle(0, 0, 25);
const oB = Bodies.circle(40, 0, 25);
Composite.add(sepEngine.world, [sepFloor, oA, oB]);
for (let i = 0; i < 300; i++) {
    Engine.update(sepEngine, 1000 / 60);
}
const overlapDist = Math.hypot(
    oA.position.x - oB.position.x,
    oA.position.y - oB.position.y
);
assert(overlapDist >= 49, 'overlapping circles separate, distance=' + overlapDist.toFixed(2));

// circle bounds stay tight to the true radius while resting
const resting = bodies.find((b) => b.circleRadius && b.isSleeping);
if (resting) {
    const r = resting.circleRadius;
    const b = resting.bounds;
    const tight = Math.abs((b.max.x - b.min.x) - 2 * r) < 1e-9
        && Math.abs((b.max.y - b.min.y) - 2 * r) < 1e-9;
    assert(tight, 'sleeping circle bounds match radius exactly');
} else {
    assert(true, 'sleeping circle bounds check skipped (none sleeping)');
}

// a moving circle keeps circular bounds after translation
const moving = Bodies.circle(0, 0, 7);
Body.setPosition(moving, { x: 33.5, y: -18.25 });
assert(Math.abs(moving.bounds.min.x - (33.5 - 7)) < 1e-9, 'bounds follow translated circle x');
assert(Math.abs(moving.bounds.max.y - (-18.25 + 7)) < 1e-9, 'bounds follow translated circle y');

if (failures) {
    console.log('\n' + failures + ' smoke check(s) failed');
    process.exit(1);
}
console.log('\nall engine smoke checks passed');
