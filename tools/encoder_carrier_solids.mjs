export function buildEncoderCarrier(cad, dimensions) {
  const { Manifold } = cad;
  const { center, size, clip_x: clipX, clip_y: clipY, clip_top: clipTop, frame_bottom: frameBottom } = dimensions;
  const [, , boardZ] = center;
  const [width, depth, thickness] = size;
  const [hx, hy] = [width / 2, depth / 2];
  const boardBottom = boardZ - thickness / 2;
  const boardTop = boardZ + thickness / 2;
  const clampBottom = boardTop + 0.2;
  const clampTop = clampBottom + 1.8;
  const spacerHeight = 20;
  const supportBottom = clipTop + spacerHeight;
  const saddleTop = supportBottom + 3.6;
  const railOuter = hy + 2;
  const railInner = hy - 1.55;
  const clampAxis = hy + 3.55;
  const clampScrews = [-13.8, 6.8];
  const sides = [-1, 1];
  const box = (x1, x2, y1, y2, z1, z2) => Manifold.cube([x2 - x1, y2 - y1, z2 - z1]).translate([x1, y1, z1]);
  const tube = (x, y, lo, hi, r, n = 48) => Manifold.cylinder(hi - lo, r, r, n).translate([x, y, lo]);
  const m3ButtonHeadHeight = 1.65;

  const ends = sides.flatMap(sign => sides.map(lateral => {
    const x = sign * (hx + 0.75);
    const y = lateral * (hy - 1.05);
    return box(x - 0.5, x + 0.5, y - 1.1, y + 1.1, boardBottom - 1, clampBottom);
  }));
  const sideFrame = sign => {
    const rail = box(-hx - 1.05, hx + 1.05, railInner, railOuter, supportBottom, boardBottom);
    const wall = box(-hx - 1.05, hx + 1.05, hy + 0.28, railOuter, boardBottom - 0.8, clampBottom);
    const lugs = clampScrews.map(x => tube(x, clampAxis, supportBottom, clampBottom, 3.15));
    const frame = Manifold.union([rail, wall, ...lugs]);
    return sign > 0 ? frame : frame.mirror([0,1,0]);
  };
  const crossbars = [
    box(clipX - 3.6, clipX + 3.6, -clipY - 3.7, clipY + 3.7, supportBottom, saddleTop),
    box(-12.6, -6.1, -railOuter, railOuter, supportBottom, saddleTop),
  ];

  const clampBores = sides.flatMap(sign => clampScrews.flatMap(x => {
    const y = sign * clampAxis;
    return [tube(x, y, supportBottom - 1, clampBottom + 1, 1.12),
      tube(x, y, supportBottom - 0.1, supportBottom + 1.95, 4.2 / Math.sqrt(3), 6)];
  }));
  const carrier = Manifold.difference([
    Manifold.union([...sides.map(sideFrame), ...crossbars, ...ends]),
    ...clampBores,
    ...sides.map(sign => tube(clipX, sign * clipY, supportBottom - 1, saddleTop + 1, 1.7)),
  ]);

  const capY = hy - 0.7;
  const cap = Manifold.difference([
    Manifold.union([
      box(-16, 11, capY, clampAxis + 1.25, clampBottom, clampTop),
      ...clampScrews.map(x => tube(x, clampAxis, clampBottom, clampTop, 2.8)),
    ]),
    ...clampScrews.map(x => tube(x, clampAxis, clampBottom - 1, clampTop + 1, 1.13)),
  ]);

  let controllerGuide = null;
  if (dimensions.controller_guide) {
    const [x,y] = dimensions.controller_guide;
    const slotHalf = 2.4;
    const wall = .85;
    const low = -.9;
    const high = 4.1;
    controllerGuide = Manifold.union([
      box(clipX + 3.05, x - slotHalf, y - 1.7, y + 1.3, saddleTop - 1.1, -1.45),
      box(x - slotHalf - wall, x - slotHalf, y - 3.1, y + slotHalf + wall, saddleTop - .25, high),
      box(x + slotHalf, x + slotHalf + wall, y - 3.1, y + slotHalf + wall, low, high),
      box(x - slotHalf - wall, x + slotHalf + wall, y + slotHalf, y + slotHalf + wall, low, high),
    ]);
  }
  const completeCarrier = controllerGuide ? Manifold.union([carrier,controllerGuide]) : carrier;
  const world = {
    'Encoder adapter carrier': completeCarrier,
    'Encoder adapter left retainer': cap,
    'Encoder adapter right retainer': cap.mirror([0,1,0]),
  };
  const fasteners = {}, tools = {};
  for (const [index, sign] of sides.entries()) {
    const y = sign * clipY;
    const spacer = tube(clipX, y, clipTop, supportBottom, 5.5 / Math.sqrt(3), 6);
    fasteners[`Encoder M3 spacer ${index + 1}`] = Manifold.difference([
      spacer, tube(clipX, y, clipTop - 1, supportBottom + 1, 1.5),
    ]);
    fasteners[`Encoder lower M3 fastener ${index + 1}`] = Manifold.union([
      tube(clipX, y, frameBottom - m3ButtonHeadHeight, frameBottom, 2.85),
      tube(clipX, y, frameBottom - 0.01, frameBottom + 12, 1.5),
    ]);
    fasteners[`Encoder upper M3 fastener ${index + 1}`] = Manifold.union([
      tube(clipX, y, saddleTop, saddleTop + 2, 2.75),
      tube(clipX, y, saddleTop - 8, saddleTop + 0.01, 1.5),
    ]);
    tools[`Encoder M3 screwdriver ${index + 1}`] = tube(clipX, y, saddleTop + 2, clampTop + 28, 3);
    // The drive yoke blocks a straight approach to the lower clip fasteners.
    const head = frameBottom - m3ButtonHeadHeight;
    tools[`Encoder lower M3 ball-end approach ${index + 1}`] =
      Manifold.cylinder(75, 1.5, 1.5, 32).rotate([0, 205, 0]).translate([clipX, y, head - .65]);
    for (const [i, x] of clampScrews.entries()) {
      const sideY = sign * clampAxis;
      const number = index * 2 + i + 1;
      fasteners[`Encoder M2 fastener ${number}`] = Manifold.union([
        tube(x, sideY, clampTop, clampTop + 1.6, 1.9),
        tube(x, sideY, clampTop - 10, clampTop + 0.01, 1),
      ]);
      fasteners[`Encoder M2 captured nut ${number}`] = Manifold.difference([
        tube(x, sideY, supportBottom + 0.22, supportBottom + 1.82, 4 / Math.sqrt(3), 6),
        tube(x, sideY, supportBottom, supportBottom + 2, 1),
      ]);
      tools[`Encoder M2 screwdriver ${number}`] = tube(x, sideY, clampTop + 1.6, clampTop + 28, 2.1);
    }
  }
  return { world, fasteners, tools, baseCarrier:carrier, controllerGuide, bench: {
    'Encoder adapter carrier': completeCarrier.translate([0, 0, -supportBottom]),
    'Encoder adapter retainer': cap.translate([0, -clampAxis, -clampBottom]),
  } };
}
