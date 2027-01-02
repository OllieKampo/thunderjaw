// Runs one WebAssembly program of cargo's, such as a file of tests, in Node's
// WASI, which gives it a clock and a place to print. tools/wasm.py has cargo
// start every test with this.
//
//     node tools/wasi.mjs <program> [words for it...]

import { existsSync } from 'node:fs';
import { readFile } from 'node:fs/promises';
import { join, resolve } from 'node:path';
import { WASI } from 'node:wasi';

const [program, ...words] = process.argv.slice(2);

// It can open no file but those in the folder that cargo has for what tests
// leave, which they know as CARGO_TARGET_TMPDIR. A program of the docs is built
// elsewhere and gets none.
const [built] = resolve(program).match(/^.*[\\/]wasm32-wasip1(?=[\\/])/) ?? [];
const left = built && join(built, 'tmp');

const wasi = new WASI({
  version: 'preview1',
  args: [program, ...words],
  env: {},
  preopens: left && existsSync(left) ? { [left]: left } : {},
});
const { instance } = await WebAssembly.instantiate(
  await readFile(program),
  wasi.getImportObject(),
);
process.exitCode = wasi.start(instance);
