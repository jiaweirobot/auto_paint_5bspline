"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.solveSmoothPath = solveSmoothPath;
/** A dedicated worker per call: cancellation always terminates that computation. */
function solveSmoothPath(start, goal, options, execution) {
    return new Promise((resolve, reject) => {
        const timeoutMs = execution.timeoutMs ?? 5000;
        if (!Number.isFinite(timeoutMs) || timeoutMs <= 0) {
            reject(new RangeError('timeoutMs must be finite and positive'));
            return;
        }
        if (execution.signal?.aborted) {
            reject(new DOMException('Search cancelled', 'AbortError'));
            return;
        }
        let worker;
        try {
            worker = new Worker(execution.workerUrl, { type: 'module' });
        }
        catch (error) {
            reject(error);
            return;
        }
        let settled = false;
        const finish = (error, result) => {
            if (settled)
                return;
            settled = true;
            clearTimeout(timer);
            execution.signal?.removeEventListener('abort', abort);
            worker.terminate();
            if (error)
                reject(error);
            else
                resolve(result);
        };
        const abort = () => finish(new DOMException('Search cancelled', 'AbortError'));
        const timer = setTimeout(() => finish(new DOMException('Search timed out; feasibility is unknown', 'TimeoutError')), timeoutMs);
        execution.signal?.addEventListener('abort', abort, { once: true });
        worker.onmessage = event => {
            if (event.data?.error)
                finish(new Error(event.data.error));
            else if (event.data?.result?.smooth_mode === true)
                finish(null, event.data.result);
            else
                finish(new Error('Invalid solver worker response'));
        };
        worker.onerror = event => { event.preventDefault(); finish(new Error(event.message || 'Solver worker failed')); };
        worker.onmessageerror = () => finish(new Error('Cannot decode solver worker response'));
        try {
            worker.postMessage({ start, goal, options });
        }
        catch (error) {
            finish(error);
        }
    });
}
