// Dedicated worker: keep dragging responsive and allow stale solves to be cancelled.
importScripts('bundle.js');
self.onmessage = async function (event) {
  try {
    const { start, goal, options } = event.data;
    self.postMessage({ result: await self.cpgen.generateSmoothPath(start, goal, options) });
  } catch (error) {
    self.postMessage({ error: error instanceof Error ? error.message : String(error) });
  }
};
