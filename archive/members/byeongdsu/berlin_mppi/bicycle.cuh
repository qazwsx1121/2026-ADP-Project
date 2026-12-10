#pragma once

#include <mppi/dynamics/dynamics.cuh>

struct F1TenthParams : public DynamicsParams
{
  enum class StateIndex : int { X, Y, YAW, SPEED, NUM_STATES };
  enum class ControlIndex : int { STEERING, ACCELERATION, NUM_CONTROLS };
  enum class OutputIndex : int { X, Y, YAW, SPEED, NUM_OUTPUTS };

  // SIM/sim_params.yaml: lf + lr.
  float wheelbase = 0.3302f;
};

class F1TenthBicycle : public MPPI_internal::Dynamics<F1TenthBicycle, F1TenthParams>
{
public:
  F1TenthBicycle()
  {
    // Steering range and development acceleration limits.
    // Acceleration bounds follow the simulator (a_max 9.51 m/s^2) with some margin.
    std::array<float2, CONTROL_DIM> bounds{{{-0.4189f, 0.4189f}, {-8.0f, 6.0f}}};
    setControlRanges(bounds);
  }

  std::string getDynamicsModelName() const override { return "F1TENTH kinematic bicycle"; }
  state_array stateFromMap(const std::map<std::string, float>& values) override
  {
    state_array state;
    state << values.at("X"), values.at("Y"), values.at("YAW"), values.at("SPEED");
    return state;
  }

  void computeDynamics(const Eigen::Ref<const state_array>& state,
                       const Eigen::Ref<const control_array>& control,
                       Eigen::Ref<state_array> derivative)
  {
    evaluate(state.data(), control.data(), derivative.data(), this->params_.wheelbase);
  }

  __device__ void computeDynamics(float* state, float* control, float* derivative,
                                  float* = nullptr)
  {
    evaluate(state, control, derivative, this->params_.wheelbase);
  }

  void updateState(const Eigen::Ref<const state_array> state, Eigen::Ref<state_array> next,
                   Eigen::Ref<state_array> derivative, float dt)
  {
    next = state + dt * derivative;
    next(3) = fmaxf(next(3), 0.0f);
  }

  __device__ void updateState(float* state, float* next, float* derivative, float dt)
  {
    for (int i = threadIdx.y; i < STATE_DIM; i += blockDim.y)
    {
      const float value = state[i] + dt * derivative[i];
      next[i] = i == 3 ? fmaxf(value, 0.0f) : value;
    }
  }

private:
  __host__ __device__ static void evaluate(const float* state, const float* control,
                                           float* derivative, float wheelbase)
  {
    const float yaw = state[2];
    const float speed = state[3];
    derivative[0] = speed * cosf(yaw);
    derivative[1] = speed * sinf(yaw);
    derivative[2] = speed * tanf(control[0]) / wheelbase;
    derivative[3] = control[1];
  }
};
