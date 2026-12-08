import { describe, it, expect } from 'vitest';
import { parseDevices, pickHeadset, openUrlCommands } from '../scripts/adb.mjs';

const LIST = (rows) => ['List of devices attached', ...rows, ''].join('\n');
const QUEST = '2G0YC1ZF7X0ABC         device usb:1-1 product:eureka model:Quest_3 device:eureka transport_id:7';
const PHONE_EMULATOR = 'emulator-5554          device product:sdk_phone64_arm64 model:Android_SDK_built_for_arm64 device:emu64a transport_id:4';
const NOT_ALLOWED = '2G0YC1ZF7X0ABC         unauthorized usb:1-1 transport_id:8';

describe('finding the headset among the devices adb lists', () => {
  it('reads serial, state and model from each row', () => {
    expect(parseDevices(LIST([QUEST, PHONE_EMULATOR]))).toEqual([
      { serial: '2G0YC1ZF7X0ABC', state: 'device', model: 'Quest_3' },
      { serial: 'emulator-5554', state: 'device', model: 'Android_SDK_built_for_arm64' },
    ]);
  });
  it('picks the Quest and leaves a phone emulator alone', () => {
    expect(pickHeadset(parseDevices(LIST([PHONE_EMULATOR, QUEST])))).toEqual({ serial: '2G0YC1ZF7X0ABC', problem: null });
  });
  it('nothing plugged in, or only an emulator: no headset', () => {
    expect(pickHeadset(parseDevices(LIST([])))).toEqual({ serial: null, problem: 'none' });
    expect(pickHeadset(parseDevices(LIST([PHONE_EMULATOR])))).toEqual({ serial: null, problem: 'none' });
  });
  it('plugged in but USB debugging not allowed yet', () => {
    expect(pickHeadset(parseDevices(LIST([PHONE_EMULATOR, NOT_ALLOWED])))).toEqual({ serial: null, problem: 'unauthorized' });
  });
  it('ignores the lines adb prints while its helper starts', () => {
    const text = '* daemon not running; starting now at tcp:5037\n* daemon started successfully\n' + LIST([QUEST]);
    expect(pickHeadset(parseDevices(text)).serial).toBe('2G0YC1ZF7X0ABC');
  });
});

describe('opening a page in the headset browser', () => {
  it('tries Meta\'s documented command first, each aimed at the one headset', () => {
    const cmds = openUrlCommands('2G0YC1ZF7X0ABC', 'http://localhost:5174/');
    expect(cmds[0]).toEqual(['-s', '2G0YC1ZF7X0ABC', 'shell', 'am', 'start', '-a', 'android.intent.action.VIEW', '-n', 'com.oculus.vrshell/.MainActivity', '-d', 'systemux://browser', '-e', 'uri', 'http://localhost:5174/']);
    expect(cmds.length).toBeGreaterThan(1);
    for (const c of cmds) expect(c.slice(0, 2)).toEqual(['-s', '2G0YC1ZF7X0ABC']);
  });
});
