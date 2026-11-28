import { readFile, mkdir, copyFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const workspace = dirname(fileURLToPath(import.meta.url));
const args = process.argv.slice(2);
const sourceFlag = args.indexOf('--cydoc');
const cydocRoot = args[sourceFlag + 1] && sourceFlag >= 0
  ? resolve(args[sourceFlag + 1])
  : process.env.CYDOC_ROOT;
if (!cydocRoot) {
  console.error('Set CYDOC_ROOT or pass --cydoc <built CyDoc 0.2.0 checkout/package>.');
  process.exit(1);
}
const source = resolve(cydocRoot);
const metadata = JSON.parse(await readFile(join(source, 'package.json'), 'utf8'));
if (metadata.name !== 'cydoc' || metadata.version !== '0.2.0') {
  throw new Error('The documentation requires CyDoc 0.2.0 exactly.');
}
const result = spawnSync(process.execPath, [
  join(source, 'tools/cli.mjs'), args.includes('--check') ? 'check' : 'build',
  join(workspace, 'cydoc.config.json'),
], { cwd: workspace, stdio: 'inherit' });
if (result.error) throw result.error;
if (result.status !== 0) process.exit(result.status ?? 1);

const notices = join(workspace, '../Documentation/DocData/notices');
await mkdir(notices, { recursive: true });
await copyFile(join(source, 'LICENSE'), join(notices, 'CyDoc.LICENSE.txt'));
const require = createRequire(join(source, 'package.json'));
for (const dependency of ['marked', 'prismjs', 'esbuild']) {
  const manifest = require.resolve(`${dependency}/package.json`);
  const folder = dirname(manifest);
  const info = JSON.parse(await readFile(manifest, 'utf8'));
  const license = dependency === 'prismjs' ? 'LICENSE' : 'LICENSE.md';
  await copyFile(join(folder, license), join(notices, `${dependency}.LICENSE.txt`));
  console.log(`Notice: ${dependency} ${info.version}`);
}
console.log(`CyVekyr manual generated with CyDoc ${metadata.version}.`);
