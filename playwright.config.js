import { defineConfig } from "@playwright/test";
export default defineConfig({
  testDir: "./browser-check/e2e",
  timeout: 90000,
  workers: 1,
  reporter: [
    ["list"],
    ["json", { outputFile: (process.env.P0_EVIDENCE_DIR || "evidence/P0/")+"browser-results.json" }],
  ],
  use: {
    baseURL: process.env.P0_BASE_URL || "http://localhost:5173",
    viewport: { width: 1440, height: 900 },
    launchOptions: {
      executablePath: process.env.CHROME_PATH || "/usr/bin/google-chrome",
      args: [
        "--no-sandbox",
        "--use-angle=swiftshader",
        "--enable-unsafe-swiftshader",
      ],
    },
    headless: true,
  },
  outputDir: (process.env.P0_EVIDENCE_DIR || "evidence/P0/")+"test-artifacts",
});
