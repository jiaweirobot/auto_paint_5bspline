/**
 * 网格搜索生成器（4 控制点版本）。
 * 控制点 P0=S、P3=E 固定，P1 = S + ds·Ts + dn1·Ns，P2 = E − de·Te + dn2·Ne，
 * 网格枚举 [ds, dn1, de, dn2]，依次经过弦向推进、端点航向、曲率过滤，
 * 最后按归一化长度+平滑度代价排序。
 */
import { GeneratorConfig, GeneratorResult, Pose } from "./types";
export declare class ControlPointGennerator {
    private configValue;
    constructor(config?: GeneratorConfig);
    setConfig(config: GeneratorConfig): void;
    config(): GeneratorConfig;
    generate(start: Pose, goal: Pose): GeneratorResult;
}
