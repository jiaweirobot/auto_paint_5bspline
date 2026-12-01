import type { Pose, SmoothOptions, SmoothResult } from './index';
export interface AsyncSolveOptions {
    /** URL of the distributed smooth-worker.mjs (HTTP, same origin). */
    workerUrl: string | URL;
    timeoutMs?: number;
    signal?: AbortSignal;
}
/** A dedicated worker per call: cancellation always terminates that computation. */
export declare function solveSmoothPath(start: Pose, goal: Pose, options: Partial<SmoothOptions>, execution: AsyncSolveOptions): Promise<SmoothResult>;
