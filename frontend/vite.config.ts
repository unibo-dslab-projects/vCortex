import { fileURLToPath, URL } from 'node:url'

import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'
import vueDevTools from 'vite-plugin-vue-devtools'
import { templateCompilerOptions } from '@tresjs/core'

// backend (crow) listens on 9002; vite (dev) and caddy (docker) forward /api and /ws to it:
// one origin, no cors
const backend = process.env.VCORTEX_BACKEND ?? 'http://localhost:9002'

// https://vite.dev/config/
export default defineConfig({
  plugins: [
    // tresjs: tells the vue compiler <TresMesh>, <TresGroup>, ... are three.js objects
    vue({ ...templateCompilerOptions }),
    vueDevTools(),
  ],
  resolve: {
    alias: {
      '@': fileURLToPath(new URL('./src', import.meta.url)),
    },
  },
  server: {
    proxy: {
      '/api': { target: backend, changeOrigin: true },
      // no changeOrigin: the backend matches Host against the page's Origin
      '/ws': { target: backend, ws: true },
    },
  },
})
