// Non-interactive equivalent of `bubblewrap init --metaquest` for the ELO Operator Trainer.
// Usage: node android/generate.mjs <manifest-url> <bubblewrap-core-dir>
import { createRequire } from 'node:module';
import { join, resolve } from 'node:path';
import { mkdirSync, writeFileSync, readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';

const [manifestUrl, coreDir] = process.argv.slice(2);
const require = createRequire(import.meta.url);
const core = require(coreDir);
const { TwaManifest, TwaGenerator, ConsoleLog } = core;

const out = resolve('android/twa');
mkdirSync(out, { recursive: true });

const twa = await TwaManifest.fromWebManifest(manifestUrl);
twa.packageId = 'com.elo.operatortrainer';
twa.name = 'ELO Operator Trainer';
twa.launcherName = 'ELO Trainer';
twa.isMetaQuest = true;
twa.minSdkVersion = 23;
twa.horizonOSAppMode = 'immersive'; // launch straight into WebXR
twa.features = { ...twa.features, horizonPlatformSDK: { enabled: true } };
twa.signingKey = { path: resolve('android/elo.keystore'), alias: 'android' };
twa.appVersionCode = 1;
twa.appVersionName = '1.0.0';

const manifestPath = join(out, 'twa-manifest.json');
await twa.saveToFile(manifestPath);
await new TwaGenerator().createTwaProject(out, twa, new ConsoleLog('generate'));
// checksum file so `bubblewrap build` does not ask to regenerate
const sum = createHash('sha1').update(readFileSync(manifestPath)).digest('hex');
writeFileSync(join(out, 'manifest-checksum.txt'), sum);
console.log('generated', out, twa.startUrl, twa.host);
