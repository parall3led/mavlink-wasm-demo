FROM nginx:alpine AS preview
COPY trajectory-lab/ /usr/share/nginx/html/trajectory-lab/
COPY examples/ /usr/share/nginx/html/examples/
RUN sed -i 's/application\/javascript[[:space:]]*js;/application\/javascript js mjs;/' /etc/nginx/mime.types
COPY index.html style.css main.js diagnostics.js replay.js evaluation.mjs openvins.mjs workbench.mjs mavlink_wasm.js mavlink_wasm.wasm eskf_wasm.js eskf_wasm.wasm stream_*.bin /usr/share/nginx/html/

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
COPY trajectory-lab/ trajectory-lab/
COPY adapters/ adapters/
COPY tools/ tools/
COPY examples/ examples/
COPY index.html style.css main.js diagnostics.js replay.js evaluation.mjs openvins.mjs workbench.mjs mavlink_wasm.js mavlink_wasm.wasm eskf_wasm.js eskf_wasm.wasm stream_*.bin ./
RUN make lab-test && node --test tests/replay.mjs tests/evaluation.mjs && npm run test:smoke && node tests/trajectory.mjs
CMD ["npm", "run", "test:browser"]
