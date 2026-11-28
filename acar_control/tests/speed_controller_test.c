#include "../speed_controller.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

static bool Near(float actual, float expected)
{
  return fabsf(actual - expected) < 0.0001f;
}

static void CheckAllPidTerms(void)
{
  /* Fixture gains exercise the arithmetic and are not motor tuning. */
  SpeedControllerConfig config = {
    .kp = 0.002f, .ki = 0.1f, .kd = 0.0001f,
    .output_limit = 0.6f, .derivative_filter_seconds = 0.03f
  };
  SpeedControllerState state = {0};
  float output;
  assert(SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  assert(Near(output, 0.06f));

  assert(SpeedController_Step(&config, &state, 100.0f, 84.0f, 0.01f, &output));
  assert(Near(state.integral, 0.036f));
  assert(Near(state.derivative, 100.0f));
  /* P = 0.032, I = 0.036 and D = -0.010 simultaneously. */
  assert(Near(output, 0.058f));
}
static void CheckStaticFeedforward(void)
{
  SpeedControllerConfig c={.kp=.002f,.ki=.006f,.feedforward_gain=.003f,
    .output_limit=.25f,.static_feedforward=.14f};
  SpeedControllerState state={0};float output=0;
  assert(SpeedController_Step(&c,&state,2,0,.01f,&output));
  assert(Near(output,.15012f)); /* kS + kV*r + P*e + I*e*dt. */
  SpeedController_Reset(&state);
  assert(SpeedController_Step(&c,&state,0,0,.01f,&output)&&output==0);
  c.ki=0;
  assert(SpeedController_Step(&c,&state,2,102,.01f,&output)&&output==0); /* P can cancel kS. */
  c.kp=0;c.ki=.1f;c.feedforward_gain=0;SpeedController_Reset(&state);
  for(unsigned i=0;i<1000;i++)assert(SpeedController_Step(&c,&state,2,4,.01f,&output));
  assert(output<.002f&&state.integral<-.13f); /* I can cancel kS without an output floor. */
  c.kp=.1f;SpeedController_Reset(&state);
  assert(SpeedController_Step(&c,&state,100,0,.01f,&output)&&output==.25f&&state.integral==0);
  SpeedController_Reset(&state);
  assert(!state.initialized&&state.integral==0&&state.derivative==0);
  c.kp=.002f;c.ki=0;c.feedforward_gain=.003f;c.static_feedforward=0;
  assert(SpeedController_Step(&c,&state,2,0,.01f,&output)&&Near(output,.01f)); /* Legacy default. */
  const float bad[]={-.001f,.25001f,NAN,INFINITY};
  for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++){
    c.static_feedforward=bad[i];state.integral=.1f;state.initialized=true;output=1;
    assert(!SpeedController_Step(&c,&state,2,0,.01f,&output));
    assert(output==0&&!state.initialized&&state.integral==0);
  }
}

int main(void)
{
  CheckAllPidTerms();
  CheckStaticFeedforward();
  SpeedControllerConfig config = {
    .kp = 0.002f, .ki = 0.0f, .kd = 0.0001f,
    .feedforward_gain = 0.0f, .output_limit = 0.6f,
    .derivative_filter_seconds = 0.03f
  };
  SpeedControllerState state = {0};
  float output = -1.0f;

  assert(SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  assert(Near(output, 0.04f));
  for (unsigned step = 0; step < 100; ++step)
  {
    assert(SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  }
  assert(Near(output, 0.04f));
  assert(Near(state.integral, 0.0f));

  /* A target step has no derivative kick when measured speed stays fixed. */
  assert(SpeedController_Step(&config, &state, 120.0f, 80.0f, 0.01f, &output));
  assert(Near(output, 0.08f));
  assert(SpeedController_Step(&config, &state, 120.0f, 84.0f, 0.01f, &output));
  assert(Near(state.derivative, 100.0f));
  assert(Near(output, 0.062f));

  /* A first-order 300 RPM/duty plant retains a speed offset with PD. */
  SpeedController_Reset(&state);
  float simulated_rpm = 0.0f;
  for (unsigned step = 0; step < 2000; ++step)
  {
    assert(SpeedController_Step(&config, &state, 100.0f, simulated_rpm,
                                0.01f, &output));
    simulated_rpm += 0.05f * (300.0f * output - simulated_rpm);
  }
  assert(fabsf(simulated_rpm - 37.5f) < 0.01f);
  assert(100.0f - simulated_rpm > 60.0f);
  assert(Near(state.integral, 0.0f));

  /* Integral action compensates a fixed 20 RPM equivalent load. */
  config.ki = 0.01f;
  config.kd = 0.0f;
  SpeedController_Reset(&state);
  simulated_rpm = 0.0f;
  for (unsigned step = 0; step < 2000; ++step)
  {
    assert(SpeedController_Step(&config, &state, 100.0f, simulated_rpm,
                                0.01f, &output));
    simulated_rpm += 0.05f * (300.0f * output - 20.0f - simulated_rpm);
  }
  assert(fabsf(simulated_rpm - 100.0f) < 0.01f);

  config.kd = 0.0f;
  config.ki = 0.1f;
  SpeedController_Reset(&state);
  assert(SpeedController_Step(&config, &state, 1000.0f, 0.0f, 0.01f, &output));
  assert(Near(output, 0.6f));
  assert(Near(state.integral, 0.0f));
  assert(SpeedController_Step(&config, &state, 0.0f, 1000.0f, 0.01f, &output));
  assert(Near(output, 0.0f));
  assert(Near(state.integral, 0.0f));
  assert(SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  assert(Near(state.integral, 0.02f));
  assert(Near(output, 0.06f));

  config.ki = 0.0f;
  assert(SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  assert(Near(state.integral, 0.0f));
  assert(Near(output, 0.04f));
  config.feedforward_gain = 0.001f;
  assert(SpeedController_Step(&config, &state, 100.0f, 100.0f, 0.01f, &output));
  assert(Near(output, 0.1f));

  assert(!SpeedController_Step(&config, &state, NAN, 80.0f, 0.01f, &output));
  assert(Near(output, 0.0f) && !state.initialized);
  assert(!SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.0f, &output));
  assert(!SpeedController_Step(&config, &state, -1.0f, 80.0f, 0.01f, &output));
  config.kp = INFINITY;
  assert(!SpeedController_Step(&config, &state, 100.0f, 80.0f, 0.01f, &output));
  assert(Near(output, 0.0f));
  SpeedController_Reset(NULL);
  puts("Speed controller regression checks passed");
  return 0;
}
