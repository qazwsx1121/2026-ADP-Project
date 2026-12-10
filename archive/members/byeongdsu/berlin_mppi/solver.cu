#include "bicycle.cuh"

#include <mppi/controllers/MPPI/mppi_controller.cuh>
#include <mppi/cost_functions/cost.cuh>
#include <mppi/feedback_controllers/DDP/ddp.cuh>
#include <mppi/sampling_distributions/colored_noise/colored_noise.cuh>

#include <algorithm>
#include <exception>
#include <cstdio>
#include <memory>

namespace
{
constexpr int horizon = 30;
constexpr int samples = 1024;
constexpr float dt = 0.05f;
constexpr int grid_size = 500;
constexpr float resolution = 0.05f;
// Footprint margin rule shared with driver.py (required_clearance).
// Normally every pose needs footprint_radius. If the current pose is already
// inside that margin (e.g. after passing close to an obstacle), demanding it at
// step 0 rejects every rollout and the car deadlocks. Instead require the
// current clearance (minus a tolerance, never below the physical floor) and let
// the requirement grow back to footprint_radius with distance travelled, so only
// paths that move away from the obstacle are accepted.
constexpr float footprint_radius = 0.19f;
constexpr float escape_floor = 0.14f;      // 0.1016 m half width + about one grid cell
constexpr float escape_tolerance = 0.01f;
constexpr float escape_slope = 0.10f;      // clearance regained per metre travelled
// Below this speed the car is creeping (PF speed noise is about +-0.1 m/s), so
// short or blocked MPPI solutions go to the forward-seeded low-speed recovery
// instead of the moving braking branch. A creeping solution must advance at
// least creep_progress(speed) over the horizon.
constexpr float creep_speed = 0.45f;

__host__ __device__ inline float creep_progress(float speed)
{
  return 0.16f + 0.30f * fmaxf(speed, 0.0f);
}

__host__ __device__ inline float escape_base(float start_clearance)
{
  return fmaxf(escape_floor, fminf(footprint_radius, start_clearance - escape_tolerance));
}

__host__ __device__ inline float required_clearance(float start_clearance, float distance)
{
  return fminf(footprint_radius, escape_base(start_clearance) + escape_slope * distance);
}

struct RaceCostParams : CostParams<F1TenthBicycle::CONTROL_DIM>
{
  float reference[horizon * 4]{};
  float clearance[grid_size * grid_size]{};
  float origin_x = 0.0f;
  float origin_y = 0.0f;
  float crash_threshold = footprint_radius;
};

class RaceCost : public Cost<RaceCost, RaceCostParams, F1TenthParams>
{
public:
  std::string getCostFunctionName() const override { return "Raceline and obstacle clearance"; }

  __host__ __device__ float footprintClearance(const float* state) const
  {
    float clearance = 10.0f;
    // Three disks cover the simulator's 0.58 x 0.2032 m footprint.
    for (int i = -1; i <= 1; ++i)
    {
      const float offset = 0.19f * i;
      const float x = state[0] + offset * cosf(state[2]);
      const float y = state[1] + offset * sinf(state[2]);
      const int col = static_cast<int>(floorf((x - params_.origin_x) / resolution));
      const int row = static_cast<int>(floorf((y - params_.origin_y) / resolution));
      if (col < 0 || col >= grid_size || row < 0 || row >= grid_size)
      {
        return 0.0f;
      }
      clearance = fminf(clearance, params_.clearance[row * grid_size + col]);
    }
    return clearance;
  }

  __device__ float computeStateCost(float* state, int step, float*, int* crash)
  {
    const float* ref = params_.reference + 4 * min(step, horizon - 1);
    const float dx = state[0] - ref[0];
    const float dy = state[1] - ref[1];
    const float heading = state[2] - ref[2];
    const float speed_error = state[3] - ref[3];
    const float clearance = footprintClearance(state);
    if (clearance < params_.crash_threshold)
    {
      *crash = 1;
      return 10000.0f;
    }
    const float clearance_error = fmaxf(0.0f, 0.38f - clearance);
    return 85.0f * clearance_error * clearance_error + 12.0f * (dx * dx + dy * dy) + 2.0f * (1.0f - cosf(heading)) +
           2.0f * speed_error * speed_error;
  }

  __device__ float terminalCost(float*, float*) { return 0.0f; }
};

using Feedback = DDPFeedback<F1TenthBicycle, horizon>;
using Sampler = mppi::sampling_distributions::ColoredNoiseDistribution<F1TenthParams>;
using RaceMppi = VanillaMPPIController<F1TenthBicycle, RaceCost, Feedback, horizon, samples, Sampler>;

Sampler::SAMPLING_PARAMS_T sampling_parameters()
{
  Sampler::SAMPLING_PARAMS_T params;
  params.std_dev[0] = 0.23f;
  params.std_dev[1] = 1.0f;
  params.exponents[0] = 1.5f;
  params.exponents[1] = 1.0f;
  return params;
}

struct Solver
{
  F1TenthBicycle model;
  RaceCost cost;
  Feedback feedback{&model, dt};
  Sampler sampler{sampling_parameters()};
  RaceMppi controller{&model, &cost, &feedback, &sampler, dt, 1, 2.0f, 1.0f};

  Solver()
  {
    auto params = controller.getParams();
    params.dynamics_rollout_dim_ = dim3(64, 1, 1);
    // The split cost kernel requires its x dimension to fit the horizon.
    params.cost_rollout_dim_ = dim3(16, 1, 1);
    controller.setParams(params);
  }
};
}

extern "C" int berlin_mppi_grid_size()
{
  return grid_size;
}

extern "C" void* berlin_mppi_create()
{
  try { return new Solver(); }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "MPPI initialization: %s\n", error.what());
    return nullptr;
  }
}

extern "C" void berlin_mppi_destroy(void* solver)
{
  delete static_cast<Solver*>(solver);
}

extern "C" int berlin_mppi_plan(void* handle, const float* state, const float* reference,
                                const float* clearance, float origin_x, float origin_y, const float* nominal, float* output)
{
  try
  {
    auto& solver = *static_cast<Solver*>(handle);
    RaceCostParams params;
    std::copy_n(reference, horizon * 4, params.reference);
    std::copy_n(clearance, grid_size * grid_size, params.clearance);
    params.origin_x = origin_x;
    params.origin_y = origin_y;
    const F1TenthBicycle::state_array initial = Eigen::Map<const F1TenthBicycle::state_array>(state);
    // Clearance can only be evaluated once the grid is known on the host side.
    solver.cost.setParams(params);
    const float start_clearance = solver.cost.footprintClearance(initial.data());
    params.crash_threshold = escape_base(start_clearance);
    solver.cost.setParams(params);
    if (start_clearance < footprint_radius)
    {
      std::fprintf(stderr, "SOLVER_ESCAPE start=%.3f base=%.3f speed=%.3f\n",
                   start_clearance, params.crash_threshold, initial[3]);
    }
    // Smallest (clearance - required clearance) along a trajectory, with the
    // requirement measured by travelled distance from the current pose.
    const auto margin_of = [&solver, start_clearance](const auto& trajectory) {
      float travelled = 0.0f;
      float margin = 10.0f;
      for (int step = 0; step < horizon; ++step)
      {
        if (step > 0)
        {
          travelled += (trajectory.template topRows<2>().col(step) -
                        trajectory.template topRows<2>().col(step - 1)).norm();
        }
        margin = std::min(margin, solver.cost.footprintClearance(trajectory.col(step).data()) -
                                      required_clearance(start_clearance, travelled));
      }
      return margin;
    };
    solver.controller.slideControlSequence(1);
    const auto previous = solver.controller.getControlSeq();
    if (nominal != nullptr)
    {
      solver.controller.updateImportanceSampler(Eigen::Map<const RaceMppi::control_trajectory>(nominal));
    }
    solver.controller.computeControl(initial, 1);
    auto path = solver.controller.getTargetStateSeq();
    const auto progress = [&initial](const auto& trajectory) {
      return (trajectory.template topRows<2>().col(horizon - 1) -
              initial.template head<2>()).norm();
    };
    const auto is_clear = [&solver, &initial, &progress, start_clearance](const auto& trajectory, const char* phase) {
      if (!trajectory.allFinite())
      {
        std::fprintf(stderr, "SOLVER_CHECK %s nonfinite speed=%.3f\n", phase, initial[3]);
        return false;
      }
      int first = -1;
      float minimum = 10.0f;
      float travelled = 0.0f;
      for (int step = 0; step < horizon; ++step)
      {
        if (step > 0)
        {
          travelled += (trajectory.template topRows<2>().col(step) -
                        trajectory.template topRows<2>().col(step - 1)).norm();
        }
        const float clearance = solver.cost.footprintClearance(trajectory.col(step).data());
        minimum = std::min(minimum, clearance);
        if (first < 0 && clearance < required_clearance(start_clearance, travelled))
        {
          first = step;
        }
      }
      const float advance = progress(trajectory);
      const char* result = first >= 0 ? "clearance" : (initial[3] <= creep_speed && advance < creep_progress(initial[3]) ? "progress" : "clear");
      if (first >= 0 || initial[3] <= creep_speed)
      {
        std::fprintf(stderr, "SOLVER_CHECK %s %s first=%d min=%.3f advance=%.3f speed=%.3f\n",
                     phase, result, first, minimum, advance, initial[3]);
      }
      return first < 0;
    };
    bool clear = is_clear(path, "primary");
    if (nominal != nullptr && initial[3] > 0.2f)
    {
      const Eigen::Map<const RaceMppi::control_trajectory> controls(nominal);
      auto candidate = path;
      F1TenthBicycle::state_array state = initial;
      float candidate_error = 0.0f;
      float sampled_error = 0.0f;
      for (int step = 0; step < horizon; ++step)
      {
        candidate.col(step) = state;
        const Eigen::Map<const Eigen::Vector2f> target(reference + 4 * std::max(0, step - 1));
        candidate_error += (state.head<2>() - target).squaredNorm();
        sampled_error += (path.col(step).template head<2>() - target).squaredNorm();
        F1TenthBicycle::state_array derivative, next;
        F1TenthBicycle::control_array control = controls.col(step);
        solver.model.computeDynamics(state, control, derivative);
        solver.model.updateState(state, next, derivative, dt);
        state = next;
      }
      const float clearance = margin_of(candidate);
      if (clearance >= 0.02f && progress(candidate) >= 0.35f &&
          (!clear || candidate_error < 0.72f * sampled_error))
      {
        std::fprintf(stderr, "SOLVER_NOMINAL margin=%.3f advance=%.3f\n", clearance, progress(candidate));
        solver.controller.updateImportanceSampler(controls);
        std::copy_n(candidate.data(), horizon * 4, output);
        return 1;
      }
    }

    if (!clear && initial[3] > creep_speed)
    {
      // Try a braking rollout while preserving the last steering sequence.
      // Publish only a new MPPI solution that passes the full footprint check.
      RaceMppi::control_trajectory seed = nominal == nullptr
          ? previous : Eigen::Map<const RaceMppi::control_trajectory>(nominal).eval();
      seed.row(1).setConstant(-2.0f);
      solver.controller.updateImportanceSampler(seed);
      solver.controller.computeControl(initial, 1);
      path = solver.controller.getTargetStateSeq();
      clear = is_clear(path, "moving_brake");
      if (!clear)
      {
        return 0;
      }
    }
    const float needed = creep_progress(initial[3]);
    if (initial[3] <= creep_speed && (!clear || progress(path) < needed))
    {
      // A stationary rollout can be collision-free and still leave the car stuck.
      // Seed the same MPPI sampler with gentle forward maneuvers on both sides.
      // Keep the longest fully checked short move as a stationary-only fallback.
      auto short_path = path;
      float short_advance = clear ? progress(path) : 0.0f;
      const auto keep_short = [&](const auto& candidate, bool checked) {
        const float advance = progress(candidate);
        const auto end = candidate.template topRows<2>().col(horizon - 1);
        const float forward = (end[0] - initial[0]) * std::cos(initial[2]) +
                              (end[1] - initial[1]) * std::sin(initial[2]);
        if (checked && forward >= 0.06f && advance > short_advance)
        {
          short_path = candidate;
          short_advance = advance;
        }
      };
      short_advance = 0.0f;
      keep_short(path, clear);
      if (nominal != nullptr)
      {
        RaceMppi::control_trajectory seed = Eigen::Map<const RaceMppi::control_trajectory>(nominal);
        seed.row(1).head(horizon / 3).setConstant(1.2f);
        solver.controller.updateImportanceSampler(seed);
        solver.controller.computeControl(initial, 1);
        path = solver.controller.getTargetStateSeq();
        const bool checked = is_clear(path, "stationary_corridor");
        keep_short(path, checked);
        if (checked && progress(path) >= needed)
        {
          std::copy_n(path.data(), horizon * 4, output);
          return 1;
        }
      }
      for (float steering : {0.0f, -0.30f, 0.30f})
      {
        RaceMppi::control_trajectory seed = RaceMppi::control_trajectory::Zero();
        seed.row(0).setConstant(steering);
        seed.row(1).head(horizon / 2).setConstant(1.2f);
        solver.controller.updateImportanceSampler(seed);
        solver.controller.computeControl(initial, 1);
        path = solver.controller.getTargetStateSeq();
        const bool checked = is_clear(path, "stationary_retry");
        keep_short(path, checked);
        if (checked && progress(path) >= needed)
        {
          std::copy_n(path.data(), horizon * 4, output);
          return 1;
        }
      }
      // Include finite, stop-ended samples when weighted averaging produces
      // almost no travel. Check them with the same model and occupancy grid.
      float best_score = -1.0e6f;
      for (float steering : {0.0f, -0.14f, 0.14f, -0.28f, 0.28f, -0.418f, 0.418f})
      {
        for (int thrust_steps : {8, 14, 20})
        {
          auto candidate = path;
          F1TenthBicycle::state_array state = initial;
          for (int step = 0; step < horizon; ++step)
          {
            candidate.col(step) = state;
            F1TenthBicycle::control_array control;
            control << steering, step < thrust_steps && state[3] < 0.28f ? 0.9f
                                : step < thrust_steps ? 0.0f : -1.8f;
            F1TenthBicycle::state_array derivative, next;
            solver.model.computeDynamics(state, control, derivative);
            solver.model.updateState(state, next, derivative, dt);
            state = next;
          }
          const float advance = progress(candidate);
          const float margin = margin_of(candidate);
          if (margin < 0.02f || advance < 0.08f)
          {
            continue;
          }
          const auto end = candidate.template topRows<2>().col(horizon - 1);
          const Eigen::Vector2f target(reference[4 * (horizon - 1)], reference[4 * (horizon - 1) + 1]);
          const float preferred = nominal == nullptr ? 0.0f : nominal[0];
          const float score = 2.0f * advance + std::min(margin + footprint_radius, 0.38f)
                              - 0.6f * (end - target).norm() - 0.18f * std::abs(steering - preferred);
          if (score > best_score)
          {
            best_score = score;
            short_path = candidate;
            short_advance = advance;
          }
        }
      }
      if (best_score > -1.0e6f)
      {
        std::fprintf(stderr, "SOLVER_RECOVERY advance=%.3f\n", short_advance);
      }
      if (short_advance >= 0.08f)
      {
        std::fprintf(stderr, "SOLVER_SHORT advance=%.3f\n", short_advance);
        std::copy_n(short_path.data(), horizon * 4, output);
        return 2;
      }
      return 0;
    }
    std::copy_n(path.data(), horizon * 4, output);
    return 1;
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "MPPI planning: %s\n", error.what());
    return -1;
  }
}
