#include "control_point_gennerator/control_point_gennerator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <utility>

#include "control_point_gennerator/bspline_curve.hpp"

namespace control_point_gennerator {

namespace {

constexpr int kVariableCount = 6;
constexpr int kCubicDegree = 3;
constexpr double kPi = 3.14159265358979323846;

enum VariableIndex {
    kDs = 0,
    kDe = 1,
    kDt2 = 2,
    kDn2 = 3,
    kDt3 = 4,
    kDn3 = 5,
};

struct GeometryFrame {
    Eigen::Vector2d start{Eigen::Vector2d::Zero()};
    Eigen::Vector2d goal{Eigen::Vector2d::Zero()};
    Eigen::Vector2d chord_tangent{Eigen::Vector2d::UnitX()};
    Eigen::Vector2d chord_normal{Eigen::Vector2d::UnitY()};
    Eigen::Vector2d start_heading{Eigen::Vector2d::UnitX()};
    Eigen::Vector2d goal_heading{Eigen::Vector2d::UnitX()};
    double length{0.0};
};

struct CandidateEvaluation {
    bool valid{false};
    double cost{std::numeric_limits<double>::infinity()};
    double maximum_abs_curvature{0.0};
    double path_length{0.0};
    double smoothness_cost{0.0};
    double normalized_path_length{0.0};
    double normalized_smoothness_cost{0.0};
    std::vector<Eigen::Vector2d> control_points;
    std::vector<double> knot_vector;
    std::vector<BsplineSample> sampled_points;
};

struct EvaluatedCandidate {
    Eigen::Matrix<double, kVariableCount, 1> variables;
    CandidateEvaluation evaluation;
};

Eigen::Vector2d headingVector(const Pose2d &pose)
{
    const double direction = pose.forward ? 1.0 : -1.0;
    return direction * Eigen::Vector2d(std::cos(pose.yaw), std::sin(pose.yaw));
}

Eigen::Vector2d normalVector(const Eigen::Vector2d &tangent)
{
    return {-tangent.y(), tangent.x()};
}

Eigen::Vector2d yawVector(double yaw)
{
    return {std::cos(yaw), std::sin(yaw)};
}

double degToRad(double degrees)
{
    return degrees * kPi / 180.0;
}

// 给定起点、终点、起点航向、终点航向，生成一条平滑曲线的某一点坐标
Eigen::Vector2d hermitePoint(
    const GeometryFrame &frame,
    double start_tangent_length,
    double goal_tangent_length,
    double t)
{
    const double tt = t * t;
    const double ttt = tt * t;
    const double h00 = 2.0 * ttt - 3.0 * tt + 1.0;
    const double h10 = ttt - 2.0 * tt + t;
    const double h01 = -2.0 * ttt + 3.0 * tt;
    const double h11 = ttt - tt;
    const Eigen::Vector2d start_derivative = start_tangent_length * frame.start_heading;
    const Eigen::Vector2d goal_derivative = goal_tangent_length * frame.goal_heading;

    return
        h00 * frame.start +
        h10 * start_derivative +
        h01 * frame.goal +
        h11 * goal_derivative;
}

std::vector<Eigen::Vector2d> makeControlPointsFromVariables(
    const GeometryFrame &frame,
    const Eigen::Matrix<double, kVariableCount, 1> &variables)
{
    std::vector<Eigen::Vector2d> points;
    points.reserve(6U);
    points.push_back(frame.start);
    points.push_back(frame.start + variables[kDs] * frame.start_heading);
    points.push_back(
        frame.start +
        variables[kDt2] * frame.chord_tangent +
        variables[kDn2] * frame.chord_normal);
    points.push_back(
        frame.goal -
        variables[kDt3] * frame.chord_tangent +
        variables[kDn3] * frame.chord_normal);
    points.push_back(frame.goal - variables[kDe] * frame.goal_heading);
    points.push_back(frame.goal);
    return points;
}

// 获得length长度的ratio作为初始值
double endpointHermiteTangentLength(
    double length,
    const VariableBounds &bounds,
    double ratio,
    bool start)
{
    const double lower = start ? bounds.ds_min : bounds.de_min;
    const double upper = start ? bounds.ds_max : bounds.de_max;
    return std::clamp(std::max(lower, length * ratio), lower, upper);
}

Eigen::Matrix<double, kVariableCount, 1> referenceVariablesFromHermite(
    const GeometryFrame &frame,
    const ControlPointGenneratorConfig &config,
    double t1,
    double t2,
    double t3,
    double t4)
{
    // 确定ds
    const double hermite_ds = endpointHermiteTangentLength(
            frame.length,
            config.bounds,
            config.normal_relax.hermite_tangent_length_ratio,
            true);

    // 确定de
    const double hermite_de = endpointHermiteTangentLength(
            frame.length,
            config.bounds,
            config.normal_relax.hermite_tangent_length_ratio,
            false);
    // 获取hermite曲线上的点，hermite_ds → 只作用于 t=0 附近（起点）
    //hermite_de → 只作用于 t=1 附近（终点）
    const Eigen::Vector2d h1 = hermitePoint(frame, hermite_ds, hermite_de, t1);
    const Eigen::Vector2d h2 = hermitePoint(frame, hermite_ds, hermite_de, t2);
    const Eigen::Vector2d h3 = hermitePoint(frame, hermite_ds, hermite_de, t3);
    const Eigen::Vector2d h4 = hermitePoint(frame, hermite_ds, hermite_de, t4);

    // 获取参考的变量
    Eigen::Matrix<double, kVariableCount, 1> reference;
    //  (h1 - start) 投影到起点航向方向上，得到"沿起点航向走了多远"的标量值
    reference[kDs] = (h1 - frame.start).dot(frame.start_heading);
    //  (goal - h4) 投影到起点航向方向上，得到"沿起点航向走了多远"的标量值
    reference[kDe] = (frame.goal - h4).dot(frame.goal_heading);
    // P2点的弦长参数、法向参数
    reference[kDt2] = (h2 - frame.start).dot(frame.chord_tangent);
    reference[kDn2] =
        (h2 - frame.start - reference[kDt2] * frame.chord_tangent).dot(frame.chord_normal);
    // P3点的弦长参数、法向参数
    reference[kDt3] = (frame.goal - h3).dot(frame.chord_tangent);
    reference[kDn3] =
        (h3 - frame.goal + reference[kDt3] * frame.chord_tangent).dot(frame.chord_normal);
    return reference;
}

std::array<double, kVariableCount> toArray(
    const Eigen::Matrix<double, kVariableCount, 1> &variables)
{
    std::array<double, kVariableCount> values{};
    for (int index = 0; index < kVariableCount; ++index) {
        values[static_cast<size_t>(index)] = variables[index];
    }
    return values;
}

void appendUniqueValue(
    double value,
    double lower,
    double upper,
    std::vector<double> *values)
{
    if (values == nullptr || value < lower - 1e-9 || value > upper + 1e-9) {
        return;
    }
    const double clamped = std::clamp(value, lower, upper);
    for (const double existing : *values) {
        if (std::abs(existing - clamped) <= 1e-9) {
            return;
        }
    }
    values->push_back(clamped);
}

std::vector<double> makeGridValues(
    double lower,
    double upper,
    double step,
    int count,
    bool use_count,
    bool include_reference_value,
    double reference)
{
    if (upper < lower) {
        return {};
    }

    std::vector<double> values;
    if (use_count) {
        if (count <= 1) {
            appendUniqueValue(reference, lower, upper, &values);
        } else {
            const double interval = (upper - lower) / static_cast<double>(count - 1);
            for (int index = 0; index < count; ++index) {
                appendUniqueValue(
                    lower + interval * static_cast<double>(index),
                    lower,
                    upper,
                    &values);
            }
        }
    } else {
        const double effective_step = step > 1e-9 ? step : std::max(upper - lower, 1.0);
        for (double value = lower; value <= upper + 1e-9; value += effective_step) {
            appendUniqueValue(value, lower, upper, &values);
        }
        appendUniqueValue(upper, lower, upper, &values);
    }

    if (include_reference_value) {
        appendUniqueValue(reference, lower, upper, &values);
    }
    std::sort(values.begin(), values.end());
    return values;
}

BsplineCurve makeConfiguredBsplineCurve(
    const ControlPointGenneratorConfig &config)
{
    return BsplineCurve(
            config.sample_step,
            kCubicDegree,
            bsplineParamModeFromInt(config.cubic_bspline_param_mode),
            bsplineBasisModeFromInt(config.cubic_bspline_basis_mode),
            bsplineControlPointMethodFromInt(config.cubic_bspline_control_point_method));
}

std::vector<Eigen::Vector2d> makeCurveControlPoints(
    const ControlPointGenneratorConfig &config,
    const std::vector<Eigen::Vector2d> &reference_points)
{
    if (!config.cubic_bspline_enabled ||
        config.cubic_bspline_control_point_method == 0) {
        return reference_points;
    }

    const BsplineCurve curve = makeConfiguredBsplineCurve(config);
    const std::vector<Eigen::Vector2d> control_points =
        curve.makeControlPoints(reference_points);
    return control_points.empty() ? reference_points : control_points;
}

BsplineSample toGeneratorSample(const BsplineCurvePoint &point)
{
    BsplineSample sample;
    sample.u = point.u;
    sample.x = point.x;
    sample.y = point.y;
    sample.yaw = point.yaw;
    sample.curvature = point.curvature;
    sample.arc_length = point.arc_length;
    return sample;
}

std::vector<BsplineSample> toGeneratorSamples(
    const std::vector<BsplineCurvePoint> &points)
{
    std::vector<BsplineSample> samples;
    samples.reserve(points.size());
    for (const auto &point : points) {
        samples.push_back(toGeneratorSample(point));
    }
    return samples;
}

bool headingMatches(
    const Eigen::Vector2d &edge,
    const Eigen::Vector2d &expected_heading,
    double tolerance_rad,
    double min_length)
{
    const double length = edge.norm();
    if (length < min_length) {
        return false;
    }
    return edge.normalized().dot(expected_heading) >= std::cos(tolerance_rad);
}

bool hasEndpointControlHeading(
    const std::vector<Eigen::Vector2d> &control_points,
    const GeometryFrame &frame,
    double tolerance_rad,
    double min_length)
{
    if (control_points.size() < 2U) {
        return false;
    }
    return
        headingMatches(
            control_points[1U] - control_points[0U],
            frame.start_heading,
            tolerance_rad,
            min_length) &&
        headingMatches(
            control_points.back() - control_points[control_points.size() - 2U],
            frame.goal_heading,
            tolerance_rad,
            min_length);
}

bool hasSampledEndpointHeading(
    const std::vector<BsplineSample> &samples,
    const GeometryFrame &frame,
    double tolerance_rad)
{
    if (samples.size() < 2U) {
        return false;
    }
    return
        yawVector(samples.front().yaw).dot(frame.start_heading) >= std::cos(tolerance_rad) &&
        yawVector(samples.back().yaw).dot(frame.goal_heading) >= std::cos(tolerance_rad);
}

bool hasChordProgression(
    const std::vector<Eigen::Vector2d> &control_points,
    const GeometryFrame &frame,
    double min_progress)
{
    const double tolerance = 1e-9;
    double previous = 0.0;
    for (size_t index = 0U; index < control_points.size(); ++index) {
        const double projection =
            (control_points[index] - frame.start).dot(frame.chord_tangent);
        if (projection < -tolerance || projection > frame.length + tolerance) {
            return false;
        }
        if (index > 0U && projection < previous + min_progress - tolerance) {
            return false;
        }
        previous = projection;
    }
    return true;
}

double smoothnessCost(
    const std::vector<Eigen::Vector2d> &control_points,
    const ObjectiveWeights &weights)
{
    double cost = 0.0;
    for (size_t index = 0U; index + 1U < control_points.size(); ++index) {
        cost += weights.first_difference *
            (control_points[index + 1U] - control_points[index]).squaredNorm();
    }
    for (size_t index = 1U; index + 1U < control_points.size(); ++index) {
        const Eigen::Vector2d second =
            control_points[index - 1U] -
            2.0 * control_points[index] +
            control_points[index + 1U];
        cost += weights.second_difference * second.squaredNorm();
    }
    for (size_t index = 0U; index + 3U < control_points.size(); ++index) {
        const Eigen::Vector2d third =
            -control_points[index] +
            3.0 * control_points[index + 1U] -
            3.0 * control_points[index + 2U] +
            control_points[index + 3U];
        cost += weights.third_difference * third.squaredNorm();
    }
    return cost;
}

double pathLength(const std::vector<BsplineSample> &samples)
{
    if (samples.empty()) {
        return 0.0;
    }
    return samples.back().arc_length;
}

double normalizedCostValue(double value, double minimum, double maximum)
{
    const double range = maximum - minimum;
    if (range <= 1e-12) {
        return 0.0;
    }
    return (value - minimum) / range;
}

bool variablesSatisfyBounds(
    const ControlPointGenneratorConfig &config,
    const Eigen::Matrix<double, kVariableCount, 1> &variables,
    double dt2_lower,
    double dt2_upper,
    double dt3_lower,
    double dt3_upper)
{
    if (variables[kDs] < config.bounds.ds_min || variables[kDs] > config.bounds.ds_max ||
        variables[kDe] < config.bounds.de_min || variables[kDe] > config.bounds.de_max ||
        variables[kDt2] < dt2_lower || variables[kDt2] > dt2_upper ||
        variables[kDt3] < dt3_lower || variables[kDt3] > dt3_upper ||
        std::abs(variables[kDn2]) > config.bounds.normal_offset_max ||
        std::abs(variables[kDn3]) > config.bounds.normal_offset_max) {
        return false;
    }

    if (config.reject_zero_normal_offsets) {
        const double epsilon = std::max(0.0, config.zero_normal_offset_epsilon);
        if (std::abs(variables[kDn2]) <= epsilon || std::abs(variables[kDn3]) <= epsilon) {
            return false;
        }
    }

    return true;
}

bool candidatePassesSimpleConstraints(
    const ControlPointGenneratorConfig &config,
    const Eigen::Matrix<double, kVariableCount, 1> &variables,
    double length)
{
    const double chord_sum_limit = config.bounds.chord_sum_max_ratio > 0.0 ?
        std::min(length - config.bounds.order_margin, config.bounds.chord_sum_max_ratio * length) :
        length - config.bounds.order_margin;
    if (variables[kDt2] + variables[kDt3] > chord_sum_limit + 1e-9) {
        return false;
    }
    const double midpoint_limit = 0.5 * length - config.midpoint_split_margin;
    if (config.enforce_midpoint_split &&
        (variables[kDt2] > midpoint_limit + 1e-9 ||
            variables[kDt3] > midpoint_limit + 1e-9)) {
        return false;
    }
    if (config.enforce_dt2_less_than_dt3 &&
        variables[kDt2] + config.dt2_dt3_margin > length - variables[kDt3] + 1e-9) {
        return false;
    }
    return true;
}

CandidateEvaluation evaluateCandidate(
    const ControlPointGenneratorConfig &config,
    const GeometryFrame &frame,
    const Eigen::Matrix<double, kVariableCount, 1> &variables,
    const Eigen::Matrix<double, kVariableCount, 1> &reference)
{
    CandidateEvaluation evaluation;
    if (!candidatePassesSimpleConstraints(config, variables, frame.length)) {
        return evaluation;
    }

    const std::vector<Eigen::Vector2d> reference_points =
        makeControlPointsFromVariables(frame, variables);
    if (config.enforce_chord_progression &&
        !hasChordProgression(reference_points, frame, config.chord_progress_margin)) {
        return evaluation;
    }

    evaluation.control_points = makeCurveControlPoints(config, reference_points);
    if (config.enforce_endpoint_heading &&
        !hasEndpointControlHeading(
            evaluation.control_points,
            frame,
            degToRad(config.endpoint_heading_tolerance_deg),
            config.endpoint_tangent_min_length)) {
        return evaluation;
    }

    const BsplineCurve curve = config.cubic_bspline_enabled ?
        makeConfiguredBsplineCurve(config) :
        BsplineCurve(
            config.sample_step,
            kCubicDegree,
            BsplineParamMode::kCentripetal,
            BsplineBasisMode::kUniformClamped,
            BsplineControlPointMethod::kDirect);
    const std::vector<Eigen::Vector2d> &knot_reference_points =
        config.cubic_bspline_enabled && config.cubic_bspline_control_point_method != 0 ?
        reference_points : evaluation.control_points;
    evaluation.knot_vector = curve.makeKnotVector(knot_reference_points);
    if (evaluation.knot_vector.empty()) {
        return evaluation;
    }

    evaluation.sampled_points = toGeneratorSamples(
            curve.sampleByArcLength(evaluation.control_points, evaluation.knot_vector));
    if (evaluation.sampled_points.size() < 2U) {
        return evaluation;
    }

    if (config.enforce_sampled_endpoint_heading &&
        !hasSampledEndpointHeading(
            evaluation.sampled_points,
            frame,
            degToRad(config.sampled_endpoint_heading_tolerance_deg))) {
        return evaluation;
    }

    evaluation.maximum_abs_curvature = curve.maximumAbsCurvature(
            evaluation.control_points,
            evaluation.knot_vector,
            config.curvature_sample_count);
    if (config.max_curvature > 0.0 &&
        evaluation.maximum_abs_curvature > config.max_curvature + 1e-9) {
        return evaluation;
    }

    (void)reference;
    evaluation.path_length = pathLength(evaluation.sampled_points);
    evaluation.smoothness_cost = smoothnessCost(evaluation.control_points, config.weights);
    evaluation.valid = true;
    return evaluation;
}

std::vector<double> dt2Values(
    const ControlPointGenneratorConfig &config,
    const Eigen::Matrix<double, kVariableCount, 1> &reference,
    double lower,
    double upper)
{
    return makeGridValues(
            lower,
            upper,
            config.grid.dt2_step,
            config.grid.dt2_count,
            config.grid.use_count,
            config.grid.include_reference_value,
            reference[kDt2]);
}

std::vector<double> dt3Values(
    const ControlPointGenneratorConfig &config,
    const Eigen::Matrix<double, kVariableCount, 1> &reference,
    double lower,
    double upper)
{
    return makeGridValues(
            lower,
            upper,
            config.grid.dt3_step,
            config.grid.dt3_count,
            config.grid.use_count,
            config.grid.include_reference_value,
            reference[kDt3]);
}

}  // namespace

ControlPointGennerator::ControlPointGennerator(
    const ControlPointGenneratorConfig &config)
    : config_(config)
{
}

void ControlPointGennerator::setConfig(
    const ControlPointGenneratorConfig &config)
{
    config_ = config;
}

const ControlPointGenneratorConfig &
ControlPointGennerator::config() const
{
    return config_;
}

// 控制点产生
bool ControlPointGennerator::generate(
    const Pose2d &start,
    const Pose2d &goal,
    ControlPointGenneratorResult *result) const
{
    // 如果是为空，悬空指针直接退出
    if (result == nullptr) {
        return false;
    }
    // 初始化控制点产生结果
    *result = ControlPointGenneratorResult{};

    GeometryFrame frame;

    frame.start = start.position();
    frame.goal = goal.position();
    frame.length = (frame.goal - frame.start).norm();   //计算弦长

    // 弦长太短了报错
    if (frame.length <= 1e-6) {
        result->error_message = "start and goal are too close";
        return false;
    }
    // 从起点指向终点的方向 弦方向
    frame.chord_tangent = (frame.goal - frame.start).normalized();
    // 弦的法向量（垂直于弦方向的单位向量）
    frame.chord_normal = normalVector(frame.chord_tangent);
    // 起点方向向量 航向方向向量（单位向量）
    frame.start_heading = headingVector(start);
    // 终点方向向量 航向方向向量（单位向量）
    frame.goal_heading = headingVector(goal);
    // 在hermite曲线采样生成四个控制点作为粗解
    const double hermite_t1 = std::clamp(config_.normal_relax.hermite_t1, 0.0, 1.0);
    const double hermite_t2 = std::clamp(config_.normal_relax.hermite_t2, 0.0, 1.0);
    const double hermite_t3 = std::clamp(config_.normal_relax.hermite_t3, 0.0, 1.0);
    const double hermite_t4 = std::clamp(config_.normal_relax.hermite_t4, 0.0, 1.0);
    // hermite曲线采样点应该是递增的，否则报错
    if (!(hermite_t1 < hermite_t2 && hermite_t2 < hermite_t3 && hermite_t3 < hermite_t4)) {
        result->error_message = "normal_relax Hermite samples must satisfy t1 < t2 < t3 < t4";
        return false;
    }

    if (config_.enforce_direct_control_points_for_heading &&
        config_.cubic_bspline_control_point_method != 0) {
        result->error_message =
            "endpoint heading hard constraint requires cubic_bspline_progressive.control_point_method=0";
        return false;
    }

    const Eigen::Matrix<double, kVariableCount, 1> reference =
        referenceVariablesFromHermite(
            frame,
            config_,
            hermite_t1,
            hermite_t2,
            hermite_t3,
            hermite_t4);

    double dt2_lower = config_.bounds.dt2_min;
    double dt3_lower = config_.bounds.dt3_min;
    double dt2_upper = std::max(config_.bounds.dt2_min, frame.length * config_.bounds.dt2_max_ratio);
    double dt3_upper = std::max(config_.bounds.dt3_min, frame.length * config_.bounds.dt3_max_ratio);

    if (config_.enforce_midpoint_split) {
        const double midpoint_upper = 0.5 * frame.length - config_.midpoint_split_margin;
        dt2_upper = std::min(dt2_upper, midpoint_upper);
        dt3_upper = std::min(dt3_upper, midpoint_upper);
    }

    if (config_.enforce_chord_progression) {
        const double start_control_projection =
            reference[kDs] * frame.start_heading.dot(frame.chord_tangent);
        const double goal_control_projection =
            reference[kDe] * frame.goal_heading.dot(frame.chord_tangent);
        dt2_lower = std::max(
                dt2_lower,
                start_control_projection + config_.chord_progress_margin);
        dt3_lower = std::max(
                dt3_lower,
                goal_control_projection + config_.chord_progress_margin);
    }

    const auto dt2_values = dt2Values(config_, reference, dt2_lower, dt2_upper);
    const auto dt3_values = dt3Values(config_, reference, dt3_lower, dt3_upper);
    const auto dn_values = makeGridValues(
            -config_.bounds.normal_offset_max,
            config_.bounds.normal_offset_max,
            config_.grid.dn_step,
            config_.grid.dn_count,
            config_.grid.use_count,
            config_.grid.include_reference_value,
            0.0);
    if (dt2_values.empty() || dt3_values.empty() || dn_values.empty()) {
        result->error_message =
            "normal_relax value set is empty, check dt2/dt3 bounds and midpoint_split_margin";
        return false;
    }

    std::vector<EvaluatedCandidate> valid_candidates;
    const int max_candidate_count = std::max(1, config_.grid.max_candidate_count);
    bool reached_candidate_limit = false;

    auto evaluateAndRecord =
    [&](const Eigen::Matrix<double, kVariableCount, 1> &variables) {
        if (result->evaluated_candidate_count >= max_candidate_count) {
            reached_candidate_limit = true;
            return false;
        }
        ++result->evaluated_candidate_count;
        const CandidateEvaluation evaluation =
            evaluateCandidate(config_, frame, variables, reference);
        if (!evaluation.valid) {
            return false;
        }
        ++result->feasible_candidate_count;
        valid_candidates.push_back({variables, evaluation});
        return true;
    };

    auto shouldStopSearch = [&]() {
        return reached_candidate_limit ||
            (config_.grid.stop_on_first_feasible && !valid_candidates.empty());
    };

    for (const double dt2 : dt2_values) {
        if (shouldStopSearch()) {
            break;
        }
        for (const double dt3 : dt3_values) {
            if (shouldStopSearch()) {
                break;
            }
            for (const double dn2 : dn_values) {
                if (shouldStopSearch()) {
                    break;
                }
                for (const double dn3 : dn_values) {
                    if (shouldStopSearch()) {
                        break;
                    }
                    Eigen::Matrix<double, kVariableCount, 1> variables = reference;
                    variables[kDt2] = dt2;
                    variables[kDn2] = dn2;
                    variables[kDt3] = dt3;
                    variables[kDn3] = dn3;
                    if (!variablesSatisfyBounds(
                            config_,
                            variables,
                            dt2_lower,
                            dt2_upper,
                            dt3_lower,
                            dt3_upper)) {
                        continue;
                    }
                    evaluateAndRecord(variables);
                }
            }
        }
    }

    if (valid_candidates.empty()) {
        std::ostringstream stream;
        stream << "no feasible normal_relax candidate found: evaluated="
            << result->evaluated_candidate_count
            << " feasible=" << result->feasible_candidate_count
            << " max_curvature=" << config_.max_curvature;
        if (reached_candidate_limit) {
            stream << " candidate_limit=" << max_candidate_count;
        }
        result->error_message = stream.str();
        return false;
    }

    double min_path_length = std::numeric_limits<double>::infinity();
    double max_path_length = -std::numeric_limits<double>::infinity();
    double min_smoothness_cost = std::numeric_limits<double>::infinity();
    double max_smoothness_cost = -std::numeric_limits<double>::infinity();
    for (const auto &candidate : valid_candidates) {
        min_path_length = std::min(min_path_length, candidate.evaluation.path_length);
        max_path_length = std::max(max_path_length, candidate.evaluation.path_length);
        min_smoothness_cost = std::min(min_smoothness_cost, candidate.evaluation.smoothness_cost);
        max_smoothness_cost = std::max(max_smoothness_cost, candidate.evaluation.smoothness_cost);
    }

    size_t best_candidate_index = 0U;
    for (size_t index = 0U; index < valid_candidates.size(); ++index) {
        auto &candidate = valid_candidates[index];
        candidate.evaluation.normalized_path_length = normalizedCostValue(
                candidate.evaluation.path_length,
                min_path_length,
                max_path_length);
        candidate.evaluation.normalized_smoothness_cost = normalizedCostValue(
                candidate.evaluation.smoothness_cost,
                min_smoothness_cost,
                max_smoothness_cost);
        candidate.evaluation.cost =
            config_.weights.length * candidate.evaluation.normalized_path_length +
            config_.weights.smoothness * candidate.evaluation.normalized_smoothness_cost;

        const auto &best = valid_candidates[best_candidate_index].evaluation;
        const bool better_cost = candidate.evaluation.cost < best.cost - 1e-12;
        const bool tie_with_lower_curvature =
            std::abs(candidate.evaluation.cost - best.cost) <= 1e-12 &&
            candidate.evaluation.maximum_abs_curvature < best.maximum_abs_curvature;
        if (better_cost || tie_with_lower_curvature) {
            best_candidate_index = index;
        }

    }

    const auto &best_candidate = valid_candidates[best_candidate_index];
    result->variables = toArray(best_candidate.variables);
    result->control_points = best_candidate.evaluation.control_points;
    result->knot_vector = best_candidate.evaluation.knot_vector;
    result->sampled_points = best_candidate.evaluation.sampled_points;
    result->maximum_abs_curvature = best_candidate.evaluation.maximum_abs_curvature;
    result->best_path_length = best_candidate.evaluation.path_length;
    result->best_smoothness_cost = best_candidate.evaluation.smoothness_cost;
    result->best_normalized_path_length = best_candidate.evaluation.normalized_path_length;
    result->best_normalized_smoothness_cost =
        best_candidate.evaluation.normalized_smoothness_cost;
    result->best_cost = best_candidate.evaluation.cost;
    result->curvature_constraint_satisfied =
        config_.max_curvature <= 0.0 ||
        result->maximum_abs_curvature <= config_.max_curvature + 1e-9;
    return true;
}

}  // namespace control_point_gennerator
