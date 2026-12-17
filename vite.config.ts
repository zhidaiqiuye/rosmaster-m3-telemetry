import { fileURLToPath, URL } from 'node:url'
import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

const BACKEND_TARGET = process.env.VITE_BACKEND_PROXY ?? 'http://127.0.0.1:8000'

export default defineConfig({
  plugins: [vue()],
  resolve: {
    alias: { '@': fileURLToPath(new URL('./src', import.meta.url)) }
  },
  server: {
    port: 5173,
    strictPort: false,
    proxy: {
      '/api': {
        target: BACKEND_TARGET,
        changeOrigin: true
      },
      '/ws': {
        target: BACKEND_TARGET,
        ws: true,
        changeOrigin: true
      }
    }
  },
  build: { chunkSizeWarningLimit: 1200 }
})
