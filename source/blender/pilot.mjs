/**
 * Pilot: turns the JSON shapes Blender grew into GLBs, through the same last
 * steps as the generator (centre the trunk, squash to what the board stretches
 * back, two materials, measure). Writes to a folder of your choice, never to
 * public/models.
 *
 *   node scripts/blender/pilot.mjs <jsonDir> <outDir>
 */
import fs from "node:fs/promises";
import path from "node:path";

import { newTree, partOf, vert, toGlb, centre, squash, MATERIALS, leafCrown, rng, POSE, OAK } from "../build-trees.mjs";
import { measureGlb } from "../measure-glb.mjs";
import { metricsFor, traitsOf } from "../build-models.mjs";

const POSES = ["upright", "broad", "lean", "twin", "tall", "wind", "upright", "broad"];
const [dir, out] = process.argv.slice(2);
await fs.mkdir(out, { recursive: true });

for (const f of (await fs.readdir(dir)).filter((x) => x.endsWith(".json"))) {
  const d = JSON.parse(await fs.readFile(path.join(dir, f), "utf8"));
  const tree = newTree();
  const seed = Number(f.replace(".json", "").split("-").pop());
  const part = partOf(tree, d.bark);
  d.wood.pos.forEach((p, i) => {
    const k = d.wood.col[i];
    vert(part, p, [part.base[0] * k[0], part.base[1] * k[1], part.base[2] * k[2]]);
  });
  part.idx.push(...d.wood.idx);
  // The crown: the board's own, over the Blender wood.
  const o = POSE[POSES[seed % POSES.length]]({ ...OAK, clumps: 6, pose: POSES[seed % POSES.length] });
  leafCrown(tree, rng(seed * 7919), o, d.top, d.tips.map((p) => ({ p })));
  centre(tree, d.height);
  squash(tree);
  const id = `tree-${f.replace(".json", "")}`;
  const glb = toGlb(tree, id);
  const file = path.join(out, `${id}.glb`);
  await fs.writeFile(file, glb);
  const m = metricsFor(await measureGlb(file), 1);
  let faces = 0; for (const pt of tree.parts.values()) faces += pt.idx.length / 3;
  console.log(id, `${faces} tris`, `${(glb.length / 1024).toFixed(0)} KB`, "cells", m.cells, "rise", m.rise, "centre", m.centre, "climb", traitsOf("Trees and plants", m.rise, id).includes?.("climb") ?? traitsOf("Trees and plants", m.rise, id));
}
