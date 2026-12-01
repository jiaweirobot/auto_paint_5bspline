#pragma once
#include <vector>
namespace port_diagnostics {
struct QpTrace {int status;int iterations;double objective;double primal;double dual;};
inline thread_local std::vector<QpTrace> trace;
}
