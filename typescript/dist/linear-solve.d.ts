/**
 * 小规模稠密线性方程组求解器：替代 Eigen 的 colPivHouseholderQr().solve()。
 * 仅用于 B 样条插值/逼近控制点计算，矩阵规模不超过控制点个数（默认 6×6），
 * 采用带部分主元的 Gauss-Jordan 消元，精度对这个小规模问题足够。
 */
/**
 * 求解 A * x = b。
 * @param a   n×n 方阵（行优先）
 * @param b   n×m 右端项（每行一个方程，m 列），插值/逼近中 m=2（x、y 两列）
 * @returns   n×m 解矩阵；若矩阵奇异返回 null
 */
export declare function solveLinearSystem(a: number[][], b: number[][]): number[][] | null;
