import { defineConfig } from 'vite';
import basicSsl from '@vitejs/plugin-basic-ssl';

// HTTPS is required for WebXR on the Quest browser when served over the LAN.
export default defineConfig(({ command }) => ({
  base: './',
  plugins: command === 'serve' && process.env.NO_SSL !== '1' ? [basicSsl()] : [],
  server: { port: 5173, host: true },
  build: { target: 'es2022', chunkSizeWarningLimit: 4000 },
  optimizeDeps: { exclude: ['@dimforge/rapier3d-compat'] },
  test: { environment: 'node', testTimeout: 30000 },
}));
