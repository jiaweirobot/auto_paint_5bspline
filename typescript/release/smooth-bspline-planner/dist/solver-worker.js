"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
const osqp_generator_1 = require("./osqp-generator");
// Dedicated worker entry. Bundled into embedded-worker.ts during package build.
globalThis.onmessage = async (event) => {
    try {
        const { start, goal, options } = event.data;
        globalThis.postMessage({ result: await (0, osqp_generator_1.generateSmoothPath)(start, goal, options) });
    }
    catch (error) {
        globalThis.postMessage({ error: error instanceof Error ? error.message : String(error) });
    }
};
