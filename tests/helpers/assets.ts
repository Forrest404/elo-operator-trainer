import { resolve } from 'node:path';
import { loadGlbFile } from '../../server/loadGlb';

export const loadGlb = (name: string) => loadGlbFile(resolve(__dirname, '../../public/assets', name));
