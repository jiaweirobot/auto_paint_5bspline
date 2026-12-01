import { solveSmoothPath } from './client';
import { embeddedWorkerSource } from './embedded-worker';
import type { HermiteConfigPatch } from './hermite-config';
export interface SplinePose { x:number; y:number; yaw:number; forward?:boolean; }
export interface SplineOptions {
  maxCurvature?:number; maxRate?:number; controlPointCount?:number;
  iterations?:number; sampleStep?:number; hermiteTangentScale?:number;
  hermiteCorridorMargin?:number; nativeConfig?:HermiteConfigPatch;
  workerUrl?:string|URL; timeoutMs?:number; signal?:AbortSignal;
}
export interface SplineSuccess {
  success:true; status:'verified'; degree:5;
  controlPoints:{x:number;y:number}[];
  curvatureBound:number; curvatureRateBound:number;
}
export interface SplineFailure {
  success:false; status:'not_found'; degree:5; controlPoints:[]; error:string;
}


/** Required pose: metres and radians. Never infer a missing heading. */
function requirePose(value: unknown, name: string): SplinePose {
  if (!value || typeof value !== 'object' || Array.isArray(value))
    throw new TypeError(`${name} must contain x, y and yaw`);
  const pose = value as Record<string, unknown>;
  for (const key of ['x', 'y', 'yaw']) {
    if (!Object.prototype.hasOwnProperty.call(value, key) || !(typeof pose[key] === 'number' && Number.isFinite(pose[key])))
      throw new TypeError(`${name}.${key} is required and must be a finite number`);
  }
  if (pose.forward !== undefined && typeof pose.forward !== 'boolean')
    throw new TypeError(`${name}.forward must be boolean`);
  return {x:pose.x as number, y:pose.y as number, yaw:pose.yaw as number, forward:(pose.forward as boolean | undefined) ?? true};
}

/**
 * Generate a verified quintic B-spline in a dedicated Worker.
 * Missing/invalid input rejects; a completed unsuccessful solve returns success=false.
 * No rejected candidate control points are exposed as an executable path.
 */
export async function generateSpline(start: SplinePose, goal: SplinePose, options: SplineOptions = {}): Promise<SplineSuccess | SplineFailure> {
  const s = requirePose(start, 'start');
  const g = requirePose(goal, 'goal');
  if (!options || typeof options !== 'object' || Array.isArray(options))
    throw new TypeError('options must be an object');
  const allowed = ['maxCurvature','maxRate','controlPointCount','iterations','sampleStep',
    'hermiteTangentScale','hermiteCorridorMargin','nativeConfig','workerUrl','timeoutMs','signal'];
  for (const key of Object.keys(options))
    if (!allowed.includes(key)) throw new TypeError(`Unknown option: ${key}`);
  const {workerUrl, timeoutMs = 5000, signal, ...solverOptions} = options;
  if (signal?.aborted) throw new DOMException('Search cancelled', 'AbortError');
  // The compiled C++/OSQP WASM and worker are embedded in this package.
  // Creating a Blob does not fetch a worker script or call an HTTP API.
  const ownedUrl = workerUrl === undefined
    ? URL.createObjectURL(new Blob([embeddedWorkerSource], {type:'text/javascript'}))
    : undefined;
  let result: Awaited<ReturnType<typeof solveSmoothPath>>;
  try {
    result = await solveSmoothPath(s, g, {...solverOptions, degree:5},
      {workerUrl:workerUrl ?? ownedUrl!, timeoutMs, signal});
  } finally {
    if (ownedUrl !== undefined) URL.revokeObjectURL(ownedUrl);
  }
  if (result.status === 'invalid') throw new TypeError(result.error_message);
  if (result.status !== 'verified') return {
    success:false, status:'not_found', degree:5, controlPoints:[],
    error:result.error_message || 'No verified path found within the configured solver budget'
  };
  return {
    success:true, status:'verified', degree:5,
    controlPoints:result.control_points.map(p => ({x:p.x,y:p.y})),
    curvatureBound:result.curvature_bound, curvatureRateBound:result.rate_bound
  };
}
