/**
 * Bakes realism into the vertex colours of finished props, without touching a triangle:
 * occlusion from rays (Blender), patchy tone, damp at the foot, moss on tops. The mesh,
 * the measurements and the size of the file stay exactly as they were.
 *
 *   node scripts/blender/polish.mjs <inRoot> <outRoot> <kit> [kit...]
 *
 * Run it right after the kit's own generator, on that output: a file already polished
 * carries a mark in its header and is skipped, so it is never darkened twice.
 * Only kits that already carry COLOR_0 (mushrooms, logs, bones, ruins).
 */
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { spawnSync } from "node:child_process";

const [inRoot, outRoot, ...kits] = process.argv.slice(2);
const BLENDER = process.env.BLENDER || path.join(os.homedir(), "monster-forge", "blender-5.3.1-windows-x64", "blender.exe");
const tmp = path.join(outRoot, ".polish-tmp");
fs.mkdirSync(tmp, { recursive: true });

const parse = (buf) => {
  const jl = buf.readUInt32LE(12);
  const json = JSON.parse(buf.slice(20, 20 + jl).toString("utf8"));
  const binStart = 20 + jl + 8;
  return { json, bin: buf.slice(binStart, binStart + buf.readUInt32LE(20 + jl)) };
};
const view = (json, bin, acc) => {
  const a = json.accessors[acc];
  const v = json.bufferViews[a.bufferView];
  return { a, off: (v.byteOffset || 0) + (a.byteOffset || 0), n: a.count };
};

const jobs = [];
const files = new Map();
for (const kit of kits) {
  const dir = path.join(inRoot, kit);
  for (const f of fs.readdirSync(dir).filter((x) => x.endsWith(".glb"))) {
    const buf = fs.readFileSync(path.join(dir, f));
    const { json, bin } = parse(buf);
    if (json.asset?.extras?.polished) continue;
    const prims = json.meshes.flatMap((m) => m.primitives);
    if (prims.some((p) => p.attributes.COLOR_0 === undefined)) continue;
    const id = f.replace(".glb", "");
    const job = { id, kit, seed: [...id].reduce((h, c) => (h * 31 + c.charCodeAt(0)) >>> 0, 7) % 100000, prims: [] };
    for (const p of prims) {
      const pos = view(json, bin, p.attributes.POSITION);
      const idx = view(json, bin, p.indices);
      const P = [];
      for (let i = 0; i < pos.n; i++) P.push([0, 4, 8].map((o) => bin.readFloatLE(pos.off + i * 12 + o)));
      const I = [];
      for (let i = 0; i < idx.n; i++) I.push(idx.a.componentType === 5125 ? bin.readUInt32LE(idx.off + i * 4) : bin.readUInt16LE(idx.off + i * 2));
      job.prims.push({ pos: P, idx: I });
    }
    jobs.push(job);
    files.set(id, { kit, f, buf });
  }
}
if (!jobs.length) {
  console.log("nothing to polish");
  process.exit(0);
}
const jobsFile = path.join(tmp, "jobs.json");
fs.writeFileSync(jobsFile, JSON.stringify(jobs));
const run = spawnSync(BLENDER, ["-b", "-P", path.join("scripts", "blender", "trees.py"), "--", jobsFile, tmp], { encoding: "utf8", maxBuffer: 1 << 28 });
if (run.status !== 0) {
  console.error((run.stderr || run.stdout).slice(-800));
  process.exit(1);
}

let done = 0;
for (const job of jobs) {
  const { kit, f, buf } = files.get(job.id);
  const mult = JSON.parse(fs.readFileSync(path.join(tmp, `${job.id}.polish.json`), "utf8"));
  const { json, bin } = parse(buf);
  const out = Buffer.from(bin);
  json.meshes.flatMap((m) => m.primitives).forEach((p, pi) => {
    const col = view(json, bin, p.attributes.COLOR_0);
    const stride = col.a.type === "VEC4" ? 4 : 3;
    for (let i = 0; i < col.n; i++) {
      for (let k = 0; k < 3; k++) {
        const o = col.off + i * stride + k;
        out[o] = Math.max(0, Math.min(255, Math.round(out[o] * mult[pi][i][k])));
      }
    }
  });
  json.asset.extras = { ...(json.asset.extras || {}), polished: 1 };
  let js = Buffer.from(JSON.stringify(json));
  js = Buffer.concat([js, Buffer.alloc((4 - (js.length % 4)) % 4, 0x20)]);
  const head = Buffer.alloc(12);
  head.writeUInt32LE(0x46546c67, 0);
  head.writeUInt32LE(2, 4);
  head.writeUInt32LE(12 + 8 + js.length + 8 + out.length, 8);
  const jh = Buffer.alloc(8);
  jh.writeUInt32LE(js.length, 0);
  jh.writeUInt32LE(0x4e4f534a, 4);
  const bh = Buffer.alloc(8);
  bh.writeUInt32LE(out.length, 0);
  bh.writeUInt32LE(0x004e4942, 4);
  const dest = path.join(outRoot, kit);
  fs.mkdirSync(dest, { recursive: true });
  fs.writeFileSync(path.join(dest, f), Buffer.concat([head, jh, js, bh, out]));
  done++;
}
fs.rmSync(tmp, { recursive: true, force: true });
console.log(`polished ${done} of ${files.size} files into ${outRoot}`);
