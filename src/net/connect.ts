import type * as THREE from 'three';
import { RemoteSim } from './RemoteSim';
import { SIM_PATH } from './protocol';

/** A RemoteSim joined to the Mac that served this page, reconnecting by itself. */
export function connectToMac(kitchen: THREE.Object3D, robotModel: THREE.Object3D, propRoot: THREE.Object3D) {
  let ws: WebSocket;
  const sim = new RemoteSim(kitchen, robotModel, propRoot, (data) => {
    // if the network is backed up, drop frames instead of queueing old hand positions
    if (ws.readyState === WebSocket.OPEN && (ws.bufferedAmount < 4096 || data.startsWith('{"t":"reset"'))) ws.send(data);
  });
  const open = () => {
    ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${SIM_PATH}`);
    ws.onmessage = (e) => sim.receive(e.data, performance.now());
    ws.onclose = () => setTimeout(open, 1000);
  };
  open();
  return sim;
}
