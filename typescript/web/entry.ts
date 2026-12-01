/**
 * 浏览器入口：把库函数挂到 window.cpgen，供 index.html 直接调用。
 * 用 esbuild 打成 IIFE 单文件（web/bundle.js），file:// 下可直接打开，无需服务器。
 */
import {
  generatePath,
  generateSmoothPath,
  defaultSmoothOptions,
  defaultConfig,
  ControlPointGennerator,
  BsplineCurve,
  bsplineBasisModeFromInt,
  bsplineParamModeFromInt,
  BsplineControlPointMethod,
} from "../src/index";

const api = {
  generatePath,
  generateSmoothPath,
  defaultSmoothOptions,
  defaultConfig,
  ControlPointGennerator,
  BsplineCurve,
  bsplineBasisModeFromInt,
  bsplineParamModeFromInt,
  BsplineControlPointMethod,
};

(globalThis as unknown as { cpgen?: typeof api }).cpgen = api;
