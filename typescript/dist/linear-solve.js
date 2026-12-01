"use strict";
/**
 * 小规模稠密线性方程组求解器：替代 Eigen 的 colPivHouseholderQr().solve()。
 * 仅用于 B 样条插值/逼近控制点计算，矩阵规模不超过控制点个数（默认 6×6），
 * 采用带部分主元的 Gauss-Jordan 消元，精度对这个小规模问题足够。
 */
Object.defineProperty(exports, "__esModule", { value: true });
exports.solveLinearSystem = solveLinearSystem;
/**
 * 求解 A * x = b。
 * @param a   n×n 方阵（行优先）
 * @param b   n×m 右端项（每行一个方程，m 列），插值/逼近中 m=2（x、y 两列）
 * @returns   n×m 解矩阵；若矩阵奇异返回 null
 */
function solveLinearSystem(a, b) {
    const n = a.length;
    if (n === 0 || a[0].length !== n || b.length !== n) {
        return null;
    }
    const m = b[0] ? b[0].length : 0;
    const width = n + m;
    // 增广矩阵 [A | b]
    const aug = new Array(n);
    for (let row = 0; row < n; ++row) {
        aug[row] = new Array(width);
        for (let col = 0; col < n; ++col) {
            aug[row][col] = a[row][col];
        }
        for (let col = 0; col < m; ++col) {
            aug[row][n + col] = b[row][col];
        }
    }
    for (let col = 0; col < n; ++col) {
        // 部分主元：选取当前列绝对值最大的行
        let pivot = col;
        for (let row = col + 1; row < n; ++row) {
            if (Math.abs(aug[row][col]) > Math.abs(aug[pivot][col])) {
                pivot = row;
            }
        }
        if (Math.abs(aug[pivot][col]) < 1e-12) {
            return null; // 奇异矩阵
        }
        if (pivot !== col) {
            const tmp = aug[col];
            aug[col] = aug[pivot];
            aug[pivot] = tmp;
        }
        // 主元行归一化
        const pivotValue = aug[col][col];
        for (let c = col; c < width; ++c) {
            aug[col][c] /= pivotValue;
        }
        // 对其余所有行消元（Gauss-Jordan）
        for (let row = 0; row < n; ++row) {
            if (row === col) {
                continue;
            }
            const factor = aug[row][col];
            if (factor === 0) {
                continue;
            }
            for (let c = col; c < width; ++c) {
                aug[row][c] -= factor * aug[col][c];
            }
        }
    }
    const solution = new Array(n);
    for (let row = 0; row < n; ++row) {
        solution[row] = aug[row].slice(n, width);
    }
    return solution;
}
//# sourceMappingURL=linear-solve.js.map