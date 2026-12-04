import { defineConfig } from "vite";

// Two pages: the PLY viewer (index.html) and the streaming SLAM demo (demo.html).
export default defineConfig({
  build: {
    rollupOptions: {
      input: {
        main: "index.html",
        demo: "demo.html",
      },
    },
  },
});
