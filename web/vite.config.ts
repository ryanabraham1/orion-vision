import { defineConfig } from 'vitest/config';
import react from '@vitejs/plugin-react';

// The daemon serves the dashboard from `/`, embeds every file in dist/ and caches /assets/*
// forever, so: relative base, hashed asset names, no external requests.
export default defineConfig({
  base: './',
  plugins: [react()],
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    sourcemap: false,
    target: 'es2022',
    assetsInlineLimit: 0,
    chunkSizeWarningLimit: 400,
  },
  server: {
    port: 5173,
    proxy: {
      '/api': { target: process.env.HYPERION_API ?? 'http://127.0.0.1:5800', changeOrigin: true },
    },
  },
  test: {
    environment: 'jsdom',
    globals: true,
    setupFiles: ['src/test/setup.ts'],
    include: ['src/**/*.test.{ts,tsx}'],
    css: false,
  },
});
