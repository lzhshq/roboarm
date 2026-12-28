import { resolve } from 'node:path';
import { defineConfig } from 'vite';

export default defineConfig({
  base: './',
  root: resolve(import.meta.dirname, 'browser-check'),
  build: {
    rollupOptions: {
      input: {
        main: resolve(import.meta.dirname, 'browser-check/index.html'),
        fr3Model: resolve(import.meta.dirname, 'browser-check/fr3-model.html'),
        parameterIdentification: resolve(import.meta.dirname, 'browser-check/parameter-identification.html'),
        identifiability: resolve(import.meta.dirname, 'browser-check/identifiability.html'),
        fr3IdentificationLab: resolve(import.meta.dirname, 'browser-check/fr3-identification.html'),
      },
    },
  },
});
