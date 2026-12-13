FROM nginx:alpine AS preview
COPY index.html style.css main.js replay.js mavlink_wasm.js mavlink_wasm.wasm stream_*.bin /usr/share/nginx/html/

# Keep this tag aligned with the Playwright version in package-lock.json.
FROM mcr.microsoft.com/playwright:v1.49.1-noble AS checks
RUN apt-get update && apt-get install -y --no-install-recommends g++ make \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
COPY package.json package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY src/ src/
COPY Makefile ./
RUN make tools
COPY tests/ tests/
COPY index.html style.css main.js replay.js mavlink_wasm.js mavlink_wasm.wasm stream_*.bin ./
RUN node --test tests/replay.mjs && npm run test:smoke && node tests/trajectory.mjs
CMD ["npm", "run", "test:browser"]
