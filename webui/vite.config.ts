import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

export default defineConfig({
  plugins: [react()],
  server: {
    port: 5173,
    proxy: {
      '/rosbridge': {
        target: 'ws://localhost:9090',
        ws: true,
        rewrite: (path) => path.replace(/^\/rosbridge/, ''),
      },
      '/video_feed': {
        target: 'http://localhost:8080',
        rewrite: (path) => path.replace(/^\/video_feed/, ''),
      },
    },
  },
})
