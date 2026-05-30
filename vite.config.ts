/// <reference types="vitest/config" />
import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";
import { fileURLToPath, URL } from "node:url";

// https://vite.dev/config/
export default defineConfig({
  // Relative base so the built app works under https://<user>.github.io/<repo>/
  // (this SPA has no client-side router, so relative asset paths are safe).
  base: "./",
  plugins: [react()],
  resolve: {
    alias: { "@": fileURLToPath(new URL("./src", import.meta.url)) },
  },
  test: {
    // Pure numerical core runs under node (fast, no jsdom). Only UI/viz needs the DOM.
    environment: "node",
    environmentMatchGlobs: [
      ["src/ui/**", "jsdom"],
      ["src/viz/**", "jsdom"],
    ],
    include: ["src/**/*.{test,spec}.{ts,tsx}"],
  },
});
