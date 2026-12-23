import { defineConfig } from 'vite';

// Relative paths: dist/ works from any folder, including a Vercel deployment.
export default defineConfig({
  base: './',
  server: { host: '127.0.0.1' },
  preview: { host: '127.0.0.1' },
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 3000,
    rollupOptions: {
      input: { main: 'index.html', splats: 'splats.html' },
    },
  },
});
