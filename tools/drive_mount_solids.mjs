import fs from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { buildEncoderCarrier } from './encoder_carrier_solids.mjs';
const [, , input, output, library] = process.argv;

const { default: load } = await import(pathToFileURL(join(library, 'manifold.js')).href);
const cad = await load();
cad.setup();
const { Manifold, Mesh } = cad;
const subtract = (...parts) => Manifold.difference(parts);
const union = (...parts) => Manifold.union(parts);
const hull = (...parts) => Manifold.hull(parts);

const scene = JSON.parse(fs.readFileSync(input, 'utf8'));
const { pitch, geometry, frame } = scene;
const circle = (x, y, lo, hi, radius) => Manifold.cylinder(hi - lo, radius, radius, 48).translate([x, y, lo]);
const block = (x, y, z, s) => Manifold.cube(s, true).translate([x, y, z]);
const seatDepth = 5.05;
const bearingHolderHeight = 12.1;
const bearingHolderAt = (x, base, radius) => {
  const end = base + bearingHolderHeight;
  return subtract(block(x, 0, (base + end) / 2, [20, 25, bearingHolderHeight]),
    circle(x, 0, base - 1, end + 1, 4.5),
    circle(x, 0, base - 1, base + seatDepth, radius),
    circle(x, 0, end - seatDepth, end + 1, radius),
    ...[-10, 10].map((v) => circle(x, v, base - 1, end + 1, 1.7)));
};
if (scene.print_fit_coupons) {
  const bearing = union(
    ...[13.05, 13.10, 13.20].map((d, i) => bearingHolderAt(i * 23, 0, d / 2)),
    ...[11.5, 34.5].map((x) => block(x, 0, 1.5, [5, 6, 3])));
  const inserts = subtract(block(19.5, 0, 2, [46.4, 7.4, 4]),
    ...[3.8, 4.0, 4.2].flatMap((d, i) => [0, 9].map((x) => circle(i * 15 + x, 0, -1, 5, d / 2))));
  fs.writeFileSync(output, JSON.stringify({ '624 bearing fit coupon': asPart(bearing),
    'M3 insert fit coupon': asPart(inserts) }));
  process.exit(0);
}
const slot = (x, y, shift, lo, hi, radius) => hull(
  circle(x - shift, y, lo, hi, radius), circle(x + shift, y, lo, hi, radius));
const taper = (x, y, lo, hi, bottom, top) => Manifold.cylinder(hi - lo, bottom, top, 48).translate([x, y, lo]);

const toWorld = (solid) => solid.transform([...frame.u, 0, ...frame.v, 0, ...frame.w, 0, ...frame.origin, 1]);
const fromMesh = ({ vertices, faces }) => {
  const triangles = faces.flatMap((face) => face.slice(1, -1).flatMap((v, i) => [face[0], v, face[i + 2]]));
  return new Manifold(new Mesh({ numProp: 3, vertProperties: new Float32Array(vertices.flat()),
    triVerts: new Uint32Array(triangles) }));
};
const otherSide = (solid) => solid.mirror([0, 1, 0]);

const { plateLo, plateHi, earSlots, boltSpacing, motorScrewSlot, driveBore, adjust, pilotSlot } = geometry;
const plateCenter = (plateLo + plateHi) / 2;
const plateThickness = plateHi - plateLo;
// Trial only. A 90-degree seat swept along the motor travel keeps the
// fastener head behind the rotating pulley. Add material at the slot edges.
const slots = [-boltSpacing / 2, boltSpacing / 2];
const seats = scene.flush_drive ? slots.map(v => hull(...[-adjust, adjust].map(du =>
  taper(pitch + du, v, plateLo - .10, plateLo + 1.55, 3.35, 1.70)))) : [];
const plate = subtract(union(
  ...(scene.flush_drive ? [block(pitch, 0, plateCenter, [13, 27, plateThickness])] : []),
  block(20.5, 0, plateCenter, [63, 24, plateThickness]),
  block(-0.5, 0, plateCenter, [21, 29, plateThickness]),
  block(24.5, -14.0, plateCenter, [17, 10, plateThickness])),
slot(pitch, 0, adjust, plateLo - 1, plateHi + 1, pilotSlot / 2),
...seats, ...slots.map((v) => slot(pitch, v, adjust, plateLo - 1, plateHi + 1, motorScrewSlot / 2)),
circle(0, 0, plateLo - 1, plateHi + 1, driveBore / 2),
...[-10, 10].flatMap((v) => [circle(0, v, plateLo - 1, plateHi + 1, 1.7),
  taper(0, v, plateLo - 0.10, plateLo + 1.75, 3.55, 1.70)]),
...earSlots.map(([u, v]) => circle(u, v, plateLo - 1, plateHi + 1, 1.7)));

const seatEnd = plateHi + bearingHolderHeight;
const bearingHolder = bearingHolderAt(0, plateHi, geometry.seatDiameter / 2);

const retainer = subtract(block(0, 0, seatEnd + 1.2, [20, 25, 2.4]),
  circle(0, 0, seatEnd - 1, seatEnd + 3, 4.5),
  ...[-10, 10].map((v) => circle(0, v, seatEnd - 1, seatEnd + 3, 1.7)));

const trayFloor = geometry.trayFloor;
const trayBottom = geometry.trayBottom;
const trayHoles = geometry.trayHoles;
const foot = block(10.75, 11, trayBottom - 2, [15, 8.5, 4]);
const earHalf = (plateLo - 4) + 2;
const shelf = toWorld(block(24.5, -15.2, earHalf, [17, 7.4, 4]));
const rail = block(19, 12, trayBottom - 2.1, [9, 4.5, 3.8]);
const upright = block(21.5, 12, trayBottom + 4.0, [4, 4.5, 14]);
const webs = [19.5, 30].map((u) => hull(
  block(21.5, 13.0, trayBottom + 9.4, [4.5, 4, 3.0]),
  toWorld(block(u, -17.4, plateLo - 3.35, [5.0, 2.6, 2.2]))));
// A shallow relief in the web for the same 25 degree ball-end driver.
// Keep it clear of the insert bores. Mirror the complete left part.
const clip = scene.encoder_carrier;
const relief = scene.flush_drive && clip ?
  [Manifold.cylinder(75, 3.05, 3.05, 48).rotate([0, 205, 0])
   .translate([clip.clip_x, clip.clip_y, clip.frame_bottom - 2.30])] : [];
const yoke = subtract(union(foot, shelf, rail, upright, ...webs), ...relief,
  ...(scene.flush_drive ? [block(-20,0,-39.8,[70,34.8,52])] : []),
  ...trayHoles.map((x) => circle(x, 11, trayBottom - 6, trayBottom + 1, scene.flush_drive ? geometry.insertDiameter / 2 : 1.7)),
  ...earSlots.map(([u, v]) => toWorld(circle(u, v, plateLo - 8, plateLo + 1, geometry.insertDiameter / 2))));

const oldTray = fromMesh(scene.tray);
let tray = subtract(oldTray, ...[11, -11].flatMap((y) => trayHoles.flatMap((x) => [
  circle(x, y, trayBottom - 1, trayFloor + 1, 1.7),
  taper(x, y, trayFloor - 1.75, trayFloor + 0.10, 1.70, 3.55),
])));
let fuseMount;
if (scene.battery_fuse_mount) {
  const { x, y, top, disconnect: [plugX, plugY, plugZ] } = scene.battery_fuse_mount;
  const uprightX = x + 7;
  const uprightBottom = trayFloor - 3;
  const upright = block(uprightX, 0, (top + uprightBottom) / 2, [3.6, 8, top - uprightBottom]);
  const foot = block(uprightX + 3, 0, trayFloor - 2, [10, 8, 4]);
  const brace = hull(block(uprightX - 2, 0, trayFloor - 2, [2, 6, 4]),
    block(uprightX, 0, top - 14, [3.6, 6, 4]));
  const crossbar = block(x + 10, 0, top - 5.5, [4, 2 * y + 10, 11]);
  const saddle = subtract(block(x + 8.1, y, top - 5.5, [7.2, 20, 11]),
    block(x, y, top - 5.5, [16.6, 16.6, 13]),
    block(x + 10, y, top - 5.5, [6, 13, 3.4]));
  fuseMount = subtract(union(upright, foot, brace, crossbar, saddle, otherSide(saddle)),
    ...[y, -y].map((side) => block(x + 10, side, top - 5.5, [6, 13, 3.4])));
  // The socket on the battery translates toward +X. Support only the fixed plug half.
  const plugSaddle = subtract(block(plugX - 5, plugY, plugZ - 6, [5, 17, 6]),
    ...[-6.5, 6.5].map((side) => block(plugX - 5, plugY + side, plugZ - 6, [3.2, 1.5, 8])));
  const plugArm = union(block(uprightX, plugY / 2, plugZ - 9.6, [3.6, -plugY + 4, 4]),
    block((uprightX + plugX - 5) / 2, plugY, plugZ - 9.6, [uprightX - plugX + 8, 5, 4]), plugSaddle);
  fuseMount = union(fuseMount, plugArm);
  if (scene.battery_fuse_mount.balance_ledge) {
    const [edgeX, parkY, bottomZ] = scene.battery_fuse_mount.balance_ledge;
    const arm = block(uprightX, parkY / 2, bottomZ - 1.25, [3.6, parkY + 4, 2.5]);
    const ledge = subtract(block(edgeX - 0.6, parkY, bottomZ - 1.25, [3.8, 9, 2.5]),
      ...[-3.3, 3.3].map((offset) => block(edgeX, parkY + offset, bottomZ - 1.25, [1.5, 1.5, 4])));
    fuseMount = union(fuseMount, arm, ledge);
  }
  tray = union(tray, fuseMount);
}
if (scene.rear_caster_holes) {
  const holes = scene.rear_caster_holes.map(([x, y]) => circle(x, y, trayBottom - 1, trayFloor + 3, 1.7));
  tray = subtract(tray, ...holes);
  if (fuseMount) fuseMount = subtract(fuseMount, ...holes);
}

const bench = { 'Motor side plate': plate, 'Bearing holder': bearingHolder, 'Bearing keeper': retainer,
  'Left drive yoke': yoke, 'Right drive yoke': otherSide(yoke), 'Lower battery tray': tray };
const worldLeft = { 'Left motor side plate': toWorld(plate), 'Left bearing holder': toWorld(bearingHolder),
  'Left bearing keeper': toWorld(retainer), 'Left drive yoke': yoke };
const world = { ...worldLeft, ...Object.fromEntries(Object.entries(worldLeft).map(([name, solid]) =>
  [name.replace(/^Left/, 'Right'), otherSide(solid)])), 'Lower battery tray': tray };
const serviceTools = {};

function addPowerBoard(dimensions) {
  const { center, size, front, back, holes, frame_anchor_x: ax, frame_bottom: z0 } = dimensions;
  const xCylinder = (from, to, y, z, radius, segments = 48) =>
    Manifold.cylinder(to - from, radius, radius, segments).rotate([0, 90, 0]).translate([from, y, z]);
  const worldHoles = holes.map(([y, z, diameter]) => [center[1] + y, center[2] + z, diameter]);
  const baseBoard = subtract(block(...center, size),
    ...worldHoles.map(([y, z, d]) => xCylinder(back - 1, front + 1, y, z, d / 2)));
  const physicalBoard = dimensions.marking_tab
    ? union(baseBoard, block(...dimensions.marking_tab.center, dimensions.marking_tab.size))
    : baseBoard;

  const sides = worldHoles.flatMap(([y, z]) => [
    block(ax + 1.0, y, z0 - 1.75, [9.4, 8.8, 3.5]),
    block(back - 2.1, y, (z0 + z) / 2 - 0.35, [3.4, 7.6, z - z0 + 5.4]),
    xCylinder(back - 1.6, back, y, z, 3.25),
  ]);
  const carrier = subtract(union(block(back - 2.6, 0, z0 - 1.75, [4.6, 26.8, 3.5]), ...sides),
    ...worldHoles.flatMap(([y, z]) => [
      circle(ax, y, z0 - 4, z0 + 1, 1.7),
      xCylinder(back - 5.5, back + 1, y, z, 1.7),
      xCylinder(back - 5.5, back - 1.6, y, z, 3.25, 6),
    ]),
    ...[-3, 3].map((y) => block(back - 2.6, y, z0 - 1.75, [6, 4.0, 1.35])));
  bench['Power board carrier'] = carrier;
  world['Power board carrier'] = carrier;
  world['Power board PCB3'] = physicalBoard;
  for (const [i, [y, z]] of worldHoles.entries()) {
    serviceTools[`Power board screw ${i + 1} driver approach`] = xCylinder(front, front + 30, y, z, 2.75);
  }
}

if (scene.power_board) addPowerBoard(scene.power_board);
const encoderCarrier = scene.encoder_carrier ? buildEncoderCarrier(cad, scene.encoder_carrier) : null;
if (encoderCarrier) {
  Object.assign(bench, encoderCarrier.bench);
  Object.assign(world, encoderCarrier.world, encoderCarrier.fasteners);
}

function asPart(solid) {
  const mesh = solid.getMesh();
  const vertices = [], faces = [], index = new Map();
  const merge = new Map(Array.from(mesh.mergeFromVert, (key, i) => [key, mesh.mergeToVert[i]]));
  const vertexId = (i) => {
    while (merge.has(i)) i = merge.get(i);
    if (!index.has(i)) {
      index.set(i, vertices.length);
      vertices.push(Array.from(mesh.vertProperties.slice(i * mesh.numProp, i * mesh.numProp + 3)));
    }
    return index.get(i);
  };
  for (let i = 0; i < mesh.triVerts.length; i += 3) {
    faces.push(Array.from(mesh.triVerts.slice(i, i + 3), vertexId));
  }
  if (solid.isEmpty() || solid.decompose().length !== 1) throw new Error('A mount must be one connected solid');
  return { vertices, faces, volume: solid.volume() };
}

function collision(a, b, tolerance) {
  const aa = a.boundingBox(), bb = b.boundingBox();
  if (!aa.min.every((x, i) => Math.min(aa.max[i], bb.max[i]) - Math.max(x, bb.min[i]) > 0.0001)) return null;
  const overlap = a.intersect(b);
  const volume = Math.abs(overlap.volume());
  return volume > tolerance ? { volume: Math.round(volume * 1000) / 1000, bounds: overlap.boundingBox() } : null;
}

const obstacleSolids = Object.fromEntries(Object.entries(scene.obstacles).map(([name, mesh]) => [name, fromMesh(mesh)]));
const overlaps = [];
const inspect = (name, shape, others, collisions = overlaps, tolerance = 0.2) => {
  for (const [other, solid] of Object.entries(others)) {
    if (other === name) continue;
    const result = collision(shape, solid, tolerance);
    if (result) collisions.push({ name, other, ...result });
  }
};
for (const [name, shape] of Object.entries(world)) {
  if (name === 'Lower battery tray') continue;
  inspect(name, shape, { ...world, ...obstacleSolids });
}
if (scene.rear_caster) {
  const own = new Set(scene.rear_caster);
  const unrelated = Object.fromEntries(Object.entries(obstacleSolids).filter(([name]) => !own.has(name)));
  for (const name of own) inspect(name, obstacleSolids[name], { ...world, ...unrelated }, overlaps, 0.005);
  // Use the mounting drawing for the bought caster's fastener interface. The cup mesh is a shell clearance envelope.
  const bracket = obstacleSolids['Rear caster bracket'];
  const flange = obstacleSolids['Rear caster flange envelope'];
  for (const name of own) {
    if (!/^Rear caster M[23] /.test(name)) continue;
    const nearby = { 'Rear caster bracket': bracket };
    if (!name.endsWith(' shaft')) nearby['Rear caster flange envelope'] = flange;
    if (obstacleSolids['Rear caster adjustment shim']) {
      nearby['Rear caster adjustment shim'] = obstacleSolids['Rear caster adjustment shim'];
    }
    inspect(name, obstacleSolids[name], nearby, overlaps, 0.005);
  }
}
const meshMap = (parts) => Object.fromEntries(Object.entries(parts).map(([name, mesh]) => [name, fromMesh(mesh)]));
const services = meshMap(scene.services ?? {});
const motorOverlaps = [];
const clearances = {};
if (scene.flush_drive) {
  function measure(key,a,b) {
    const gap = a.minGap(b,12);
    const overlap = gap < 0.0001 ? Math.abs(a.intersect(b).volume()) : 0;
    if (overlap > 0.0001) motorOverlaps.push({ name:key, volume:overlap });
    clearances[key]=+gap.toFixed(5);
  }
  // Distances from the maximum pack, enlarged motor slot, housing and
  // straight end of its cable. Exclude the nominally seated mating faces.
  const pack=obstacleSolids['Tattu 3S 850 mAh reference volume'];
  const tool=encoderCarrier.tools['Encoder lower M3 ball-end approach 2'];
  for (const label of ['Left','Right']) {
    const approach=label==='Left'?tool:otherSide(tool);
    const y=world[label+' drive yoke'];
    measure(label+' yoke to battery',y,pack);
    measure(label+' yoke to lower driver',y,approach);
    measure(label+' plate to pack',world[label+' motor side plate'],pack);
    for(const [name,solid] of Object.entries(obstacleSolids)) {
      if(!name.startsWith(label+' '))continue;
      if(/16T pulley|6 mm belt|4 mm gearbox shaft|NFP encoder motor/.test(name)){
        measure(name+' to lower driver',solid,approach);
        measure(name+' to pack',solid,pack);
        measure(name+' to yoke',solid,y);
      }
    }
  }
}
const pulleyFitOverlaps = [];
if (scene.motor_screen) {
  for (const name of scene.motor_screen) {
    const side = name.split(' ')[0];
    const movingPrefix = new RegExp(`^${side} (NFP encoder motor|encoder lead bend|4 mm gearbox shaft|16T pulley|6 mm belt)`);
    const nearby = Object.fromEntries(Object.entries({ ...world, ...obstacleSolids, ...services })
      .filter(([other]) => !movingPrefix.test(other)));
    inspect(name, obstacleSolids[name], nearby, motorOverlaps, 0.005);
  }
}
if (scene.pulley_fit_keepouts) {
  for (const name of scene.pulley_fit_keepouts) {
    const side = name.split(' ')[0];
    const allowed = new RegExp(`^${side} (16T pulley|20T pulley|6 mm belt|4 mm gearbox shaft|4 mm wheel shaft)`);
    const nearby = Object.fromEntries(Object.entries({ ...world, ...obstacleSolids, ...services })
      .filter(([other]) => !allowed.test(other)));
    inspect(name, obstacleSolids[name], nearby, pulleyFitOverlaps, 0.02);
  }
}
if (scene.services) {
  for (const [name, volume] of Object.entries(services)) {
    const ownConnector = name.replace(' wiring and withdrawal', ' body');
    const nearby = { ...world, ...obstacleSolids, ...services };
    delete nearby[ownConnector];
    inspect(name, volume, nearby);
  }
  for (const [name, volume] of Object.entries(serviceTools)) inspect(name, volume, { ...world, ...obstacleSolids });
}

const harnessOverlaps = [];
const powerProbeAccess = {};
const ballastTieOverlaps = [];
const coreScreenOverlaps = [];
if (scene.harness) {
  const harness = Object.fromEntries(Object.entries(scene.harness).map(([name, lead]) => [name, fromMesh(lead.mesh)]));
  const fixtures = meshMap(scene.harness_fixture);
  const serviceOwners = scene.service_fixture_owner ?? {};
  const nearby = { ...world, ...obstacleSolids, ...services, ...meshMap(scene.harness_services), ...fixtures };
  if (fuseMount) {
    const { ['Lower battery tray']: _tray, ...unrelated } = world;
    inspect('Battery fuse mount', fuseMount, { ...unrelated, ...obstacleSolids }, harnessOverlaps, 0.005);
  }
  for (const [name, lead] of Object.entries(scene.harness)) {
    const filtered = Object.fromEntries(Object.entries(nearby).filter(([other]) =>
      !lead.own_services.some((service) => other === service || other.startsWith(`${service}, motor adjustment `))));
    if (lead.guide_fit_mesh) {
      filtered['Encoder adapter carrier'] = encoderCarrier.baseCarrier;
      inspect(name, fromMesh(lead.guide_fit_mesh), { 'J402 wire guide': encoderCarrier.controllerGuide }, harnessOverlaps, 0.005);
    }
    inspect(name, harness[name], filtered, harnessOverlaps, 0.005);
  }
  for (const [name, fixture] of Object.entries(fixtures)) {
    const filtered = { ...nearby };
    delete filtered[name.replace(/ body$/, ' wiring and withdrawal')];
    for (const [service, fixtureName] of Object.entries(serviceOwners)) {
      if (fixtureName === name) delete filtered[service];
    }
    inspect(name, fixture, filtered, harnessOverlaps, 0.005);
  }
  for (const name of scene.harness_fixture_services ?? []) {
    const filtered = { ...nearby };
    delete filtered[serviceOwners[name] ?? name.replace(' wiring and withdrawal', ' body')];
    inspect(name, nearby[name], filtered, harnessOverlaps, 0.005);
  }
  if (encoderCarrier) {
    for (const [name, tool] of Object.entries(encoderCarrier.tools)) {
      inspect(name, tool, { ...nearby, ...harness }, harnessOverlaps, 0.005);
    }
    // Both edge clamps and encoder plugs come off before lifting the PCB from its seat.
    const remainingHardware = Object.fromEntries(Object.entries(world).filter(([name]) =>
      !name.startsWith('Encoder M2 ') && !name.endsWith(' retainer')));
    const fixedLeads = Object.fromEntries(Object.entries(harness).filter(([name]) =>
      !scene.harness[name].own_services.some(service => service.startsWith('Encoder adapter J50'))));
    for (const [name, volume] of Object.entries(meshMap(scene.encoder_board_service))) {
      inspect(name, volume, { ...remainingHardware, ...obstacleSolids, ...fixedLeads }, harnessOverlaps, 0.005);
    }
  }
  const remaining = { ...harness };
  if (scene.harness_shared_joint) {
    const { leads: [first, second], mesh } = scene.harness_shared_joint;
    // Individual clearance envelopes can share the fixed-pitch plug approach.
    // Keep the nominal wires collision-free there and keep full clearance elsewhere.
    inspect(first, fromMesh(scene.harness[first].nominal_mesh),
      { [second]: fromMesh(scene.harness[second].nominal_mesh) }, harnessOverlaps, 0.005);
    inspect(first, harness[first].subtract(fromMesh(mesh)), { [second]: harness[second] }, harnessOverlaps, 0.005);
    delete remaining[first];
    inspect(first, harness[first], Object.fromEntries(Object.entries(remaining).filter(([name]) => name !== second)),
      harnessOverlaps, 0.005);
  }
  for (const [name, lead] of Object.entries(remaining)) {
    delete remaining[name];
    inspect(name, lead, remaining, harnessOverlaps, 0.005);
  }
  // Check the instrument against installed solids and the tolerance envelope of each lead.
  // Plug withdrawal volumes are intentionally omitted because the scope measurement is static.
  const installed = { ...obstacleSolids, ...world, ...fixtures, ...harness };
  const coreObstacles = { ...installed };
  delete coreObstacles['RT1180 module provisional volume'];
  const coreServiceObstacles = { ...coreObstacles };
  for (const part of new Set(scene.core_service_disconnected ?? [])) {
    if (!Object.hasOwn(coreServiceObstacles, part)) throw new Error(`Missing installed core service part: ${part}`);
    delete coreServiceObstacles[part];
  }
  for (const [name, shape] of Object.entries(meshMap(scene.core_screen ?? {}))) {
    inspect(name, shape, name === 'Measured core envelope' ? coreObstacles : coreServiceObstacles,
      coreScreenOverlaps, 0.005);
  }
  const ties = meshMap(scene.ballast_ties ?? {});
  for (const [name, shape] of Object.entries(ties)) {
    inspect(name, shape, { ...nearby, ...harness, ...ties }, ballastTieOverlaps, 0.005);
  }
  for (const [name, [needle, handle]] of Object.entries(scene.power_probe_approaches ?? {})) {
    const collisions = [];
    inspect('tip', fromMesh(needle), installed, collisions, 0.001);
    inspect('body', fromMesh(handle), installed, collisions, 0.001);
    powerProbeAccess[name] = collisions;
  }
}

const serialize = (parts) => Object.fromEntries(Object.entries(parts).map(([name, solid]) => [name, asPart(solid)]));
const plateContours = plate.slice(plateHi - 0.1).toPolygons();
fs.writeFileSync(output, JSON.stringify({ bench: serialize(bench), world: serialize(world), overlaps,
  harness_overlaps: harnessOverlaps, power_probe_access: powerProbeAccess,
  ...(scene.flush_drive ? {drive_clearances:clearances} : {}),
  ...(scene.motor_screen ? { motor_overlaps: motorOverlaps } : {}),
  ...(scene.pulley_fit_keepouts ? { pulley_fit_overlaps: pulleyFitOverlaps } : {}),
  ballast_tie_overlaps: ballastTieOverlaps, core_screen_overlaps: coreScreenOverlaps, plate_contours: plateContours }));
