import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
import tailwindcss from '@tailwindcss/vite'
import fs from 'fs'
import path from 'path'

// https://vitejs.dev/config/
export default defineConfig({
  plugins: [
    react(), 
    tailwindcss(),
    {
      name: 'serve-data-js',
      configureServer(server) {
        server.middlewares.use((req, res, next) => {
          // Serve data.js from the parent directory during development
          if (req.url.startsWith('/data.js')) {
            const dataPath = path.resolve(__dirname, '../data.js');
            if (fs.existsSync(dataPath)) {
              res.setHeader('Content-Type', 'application/javascript');
              res.end(fs.readFileSync(dataPath));
              return;
            }
          }
          next();
        });
      }
    }
  ],
  base: './',
  build: {
    outDir: 'dist',
  }
})
