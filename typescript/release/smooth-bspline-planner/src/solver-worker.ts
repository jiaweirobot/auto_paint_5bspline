import { generateSmoothPath } from './osqp-generator';
import type { Pose } from './types';
import type { SmoothOptions } from './smooth-generator';

// Dedicated worker entry. Bundled into embedded-worker.ts during package build.
globalThis.onmessage = async (event: MessageEvent<{start:Pose;goal:Pose;options:Partial<SmoothOptions>}>) => {
  try {
    const {start,goal,options} = event.data;
    globalThis.postMessage({result:await generateSmoothPath(start,goal,options)});
  } catch (error) {
    globalThis.postMessage({error:error instanceof Error ? error.message : String(error)});
  }
};
