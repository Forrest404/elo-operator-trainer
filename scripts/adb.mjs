// Helpers for talking to a plugged-in Meta Quest through adb (Android's USB tool).
import { existsSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { homedir } from 'node:os';
import { join } from 'node:path';

/** The rows of `adb devices -l` as { serial, state, model }. */
export function parseDevices(text) {
  const out = [];
  for (const line of text.split(/\r?\n/)) {
    const m = /^(\S+)\s+(device|unauthorized|offline|no permissions\S*)\b(.*)$/.exec(line);
    if (!m || line.startsWith('*')) continue;
    const model = /\bmodel:(\S+)/.exec(m[3]);
    out.push({ serial: m[1], state: m[2], ...(model ? { model: model[1] } : {}) });
  }
  return out;
}

/**
 * Which device is the headset. Phone emulators and other Android devices are never touched.
 * problem: 'none' (no headset), 'unauthorized' (plugged in, USB debugging not allowed yet).
 */
export function pickHeadset(devices) {
  const real = devices.filter((d) => !d.serial.startsWith('emulator-'));
  const quest = real.find((d) => d.state === 'device' && /quest/i.test(d.model ?? ''));
  if (quest) return { serial: quest.serial, problem: null };
  if (real.some((d) => d.state === 'unauthorized')) return { serial: null, problem: 'unauthorized' };
  return { serial: null, problem: 'none' };
}

/** adb argument lists that open a page in the Quest browser, most reliable first. */
export function openUrlCommands(serial, url) {
  const start = ['-s', serial, 'shell', 'am', 'start'];
  return [
    // Meta's documented system deep link
    [...start, '-a', 'android.intent.action.VIEW', '-n', 'com.oculus.vrshell/.MainActivity', '-d', 'systemux://browser', '-e', 'uri', url],
    [...start, '-n', 'com.oculus.vrshell/.MainActivity', '-a', 'android.intent.action.MAIN', '-d', 'apk://com.oculus.browser', '-e', 'uri', url],
    // plain Android: whichever app opens web links
    [...start, '-a', 'android.intent.action.VIEW', '-d', url],
  ];
}

/** Where adb is on this computer, or null. */
export function findAdb() {
  const exe = process.platform === 'win32' ? 'adb.exe' : 'adb';
  const home = homedir();
  const places = [
    exe, // on the PATH
    ...[process.env.ANDROID_HOME, process.env.ANDROID_SDK_ROOT].filter(Boolean).map((d) => join(d, 'platform-tools', exe)),
    join(home, 'Library/Android/sdk/platform-tools', exe),
    join(home, 'AppData/Local/Android/Sdk/platform-tools', exe),
    join(home, 'Android/Sdk/platform-tools', exe),
    join(home, '.bubblewrap/android_sdk/platform-tools', exe),
    '/opt/homebrew/bin/adb',
    '/usr/local/bin/adb',
  ];
  for (const p of places) {
    if (p !== exe && !existsSync(p)) continue;
    const r = spawnSync(p, ['version'], { encoding: 'utf8' });
    if (r.status === 0) return p;
  }
  return null;
}

/** Run adb and return { ok, text }. */
export function adb(path, args) {
  const r = spawnSync(path, args, { encoding: 'utf8' });
  const text = `${r.stdout ?? ''}${r.stderr ?? ''}`;
  return { ok: r.status === 0 && !/^Error|Exception/m.test(text), text };
}
