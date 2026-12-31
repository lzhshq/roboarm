import { resolve } from 'node:path';
import { readFileSync } from 'node:fs';
import { defineConfig } from 'vite';

// The root and the historical FR3 direct link use the same platform shell.
const oldAnchors = `<script>if (/^#(?:top|roadmap|demos|unit-0[1-9])$/.test(location.hash)) location.replace('./legacy/' + location.hash);</script>`;
const rootEntry = {
  name: 'roboarm-root',
  enforce: 'post',
  configureServer(server) {
    server.middlewares.use((req, _res, next) => {
      if (/^\/(?:index\.html)?(?:\?|$)/.test(req.url)) req.url = '/fr3-model.html' + (req.url.match(/\?.*/)?.[0] ?? '');
      next();
    });
  },
  transformIndexHtml(html) {
    return process.env.VITE_IDENTIFICATION_MODE === 'static' ? html.replace('id="legacy-guide" href="./legacy-guide.html"', 'id="legacy-guide" href="./legacy/"') : html;
  },
  generateBundle(_options, bundle) {
    const platform = bundle['fr3-model.html'];
    if (!platform || typeof platform.source !== 'string') throw new Error('Missing FR3 entry HTML');
    this.emitFile({ type: 'asset', fileName: 'index.html', source: platform.source.replace('<head>', '<head>' + (process.env.VITE_IDENTIFICATION_MODE === 'static' ? oldAnchors : '')) });
    this.emitFile({ type: 'asset', fileName: 'MODEL-LICENSE.txt', source: readFileSync(new URL('./browser-check/MODEL-LICENSE.txt', import.meta.url)) });
  },
};
const backend = `http://127.0.0.1:${process.env.ROBOARM_ID_PORT ?? 8766}`;
const proxy = Object.fromEntries(['/fit', '/validate', '/health'].map(path => [path, {target: backend, changeOrigin: false}]));

export default defineConfig({
  base: './',
  plugins: [rootEntry],
  server: {host:'127.0.0.1', proxy},
  preview: {host:'127.0.0.1', proxy},
  root: resolve(import.meta.dirname, 'browser-check'),
  build: {
    rollupOptions: {
      input: {
        legacyGuide: resolve(import.meta.dirname, 'browser-check/legacy-guide.html'),
        fr3Model: resolve(import.meta.dirname, 'browser-check/fr3-model.html'),
        fr3Torque: resolve(import.meta.dirname, 'browser-check/fr3-torque.html'),
        fr3JointLegacy: resolve(import.meta.dirname, 'browser-check/fr3-joint-legacy.html'),
        parameterIdentification: resolve(import.meta.dirname, 'browser-check/parameter-identification.html'),
        identifiability: resolve(import.meta.dirname, 'browser-check/identifiability.html'),
        fr3IdentificationLab: resolve(import.meta.dirname, 'browser-check/fr3-identification.html'),
      },
    },
  },
});
