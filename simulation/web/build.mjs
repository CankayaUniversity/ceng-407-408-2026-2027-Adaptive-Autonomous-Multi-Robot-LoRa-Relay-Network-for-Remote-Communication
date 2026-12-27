// Compiles algorithms/ + core/ to WebAssembly and packs everything into one
// self-contained page: simulation/index.html (works offline, by double-click).
import { execFileSync } from "node:child_process";
import { mkdirSync, readFileSync, readdirSync, writeFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const web = dirname(fileURLToPath(import.meta.url)), sim = dirname(web), alg = join(sim, "../algorithms");
const cFiles = (d) => readdirSync(d).filter((f) => f.endsWith(".c")).map((f) => join(d, f));
mkdirSync(join(sim, "build"), { recursive: true });
const wasm = join(sim, "build/sim.wasm");
execFileSync(process.env.CLANG || "clang", [
  "--target=wasm32", "-std=c11", "-O2", "-fno-math-errno", "-fno-builtin", "-nostdlib", "-Wall", "-Wextra",
  "-isystem", join(web, "libc"), "-I", join(alg, "include"), "-I", join(sim, "core"),
  "-Wl,--no-entry", "-Wl,--allow-undefined", "-Wl,-z,stack-size=262144",
  "-o", wasm, join(web, "wasm_api.c"), ...cFiles(join(sim, "core")), ...cFiles(join(alg, "src")),
], { stdio: "inherit" });

const read = (f) => readFileSync(join(web, f), "utf8");
const parts = {
  "/*STYLE*/": read("style.css"),
  "/*WASM*/": readFileSync(wasm).toString("base64"),
  "/*RESULTS*/": read("results.json"),
  "/*SCRIPT*/": ["text.js", "scene.js", "app.js"].map(read).join("\n"),
};
let page = read("page.html");
for (const [mark, text] of Object.entries(parts)) page = page.replace(mark, () => text);
writeFileSync(join(sim, "index.html"), page);
console.log(`index.html ${(page.length / 1024).toFixed(0)} KB, wasm ${(readFileSync(wasm).length / 1024).toFixed(0)} KB`);
