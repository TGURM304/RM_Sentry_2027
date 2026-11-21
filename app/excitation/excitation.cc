#include "excitation.h"
#include <math.h>

typedef struct {
    float frequency;      // Hz
    uint16_t duration;    // ms
} sweep_point_t;

static const sweep_point_t yaw_points[] = {
    {  1.0f, 3000 },
    {  1.5f, 2000 },
    {  2.0f, 1500 },
    {  3.0f, 1000 },
    {  5.0f,  600 },
    {  7.0f, 1000 },
    { 10.0f,  500 },
    { 15.0f,  600 },
    { 20.0f,  500 },
    { 25.0f,  520 },
    { 30.0f,  500 },
    { 40.0f,  500 },
    { 50.0f,  500 },
    { 60.0f,  500 },
    { 70.0f,  500 },
    { 80.0f,  500 },
    { 90.0f,  500 },
    {100.0f,  500 },
    {120.0f,  500 },
    {140.0f,  500 },
    {160.0f,  500 },
    {180.0f,  500 },
    {200.0f,  500 }
};

static const sweep_point_t pitch_points[] = {
    {  1.00f, 3000 },
    {  1.50f, 2000 },
    {  1.75f, 4000 },
    {  2.00f, 1500 },
    {  2.25f, 4000 },
    {  2.50f, 1200 },
    {  2.75f, 4000 },
    {  3.00f, 1000 },
    {  3.25f, 4000 },
    {  3.50f, 2000 },
    {  3.75f,  800 },
    {  4.00f,  750 },
    {  4.25f, 4000 },
    {  4.50f, 2000 },
    {  4.75f, 4000 },
    {  5.00f,  600 },
    {  7.00f, 1000 },
    { 10.00f,  500 },
    { 15.00f,  600 },
    { 20.00f,  500 },
    { 25.00f,  520 },
    { 30.00f,  500 },
    { 40.00f,  500 },
    { 50.00f,  500 },
    { 60.00f,  500 },
    { 70.00f,  500 },
    { 80.00f,  500 },
    { 90.00f,  500 },
    {100.00f,  500 },
    {120.00f,  500 },
    {140.00f,  500 },
    {160.00f,  500 },
    {180.00f,  500 },
    {200.00f,  500 }
};

typedef struct {
    float initial;       // 阶跃前的值
    float amplitude;     // 阶跃增量，可正可负
    uint32_t time;       // 阶跃发生时间，ms
    uint32_t count;
} step_t;

static float sweep_update(sweep_state_t *state,
                          const sweep_point_t *points,
                          uint8_t point_count,
                          float amplitude_low,
                          float amplitude)
{
    if (state->index < point_count &&
        state->count >= points[state->index].duration) {
        state->count = 0;
        ++state->index;
    }

    if (state->index >= point_count) {
        state->frequency = 0.0f;
        return 0.0f;
    }

    state->frequency = points[state->index].frequency;

    const float output =
        (state->frequency < 5.0f ? amplitude_low : amplitude) *
        sinf(0.0062831853f * state->frequency * state->count);

    ++state->count;
    return output;
}

float dm4310_sweep(yaw_sweep_t *sweep)
{
    return sweep_update(
        &sweep->state,
        yaw_points,
        sizeof(yaw_points) / sizeof(yaw_points[0]),
        sweep->amplitude_low,
        sweep->amplitude
    );
}

float gm6020_sweep(yaw_sweep_t *sweep)
{
    return sweep_update(
        &sweep->state,
        yaw_points,
        sizeof(yaw_points) / sizeof(yaw_points[0]),
        sweep->amplitude_low,
        sweep->amplitude
    );
}

float pitch_sweep(pitch_sweep_t *sweep)
{
    return sweep_update(
        &sweep->state,
        pitch_points,
        sizeof(pitch_points) / sizeof(pitch_points[0]),
        sweep->amplitude,
        sweep->amplitude
    );
}
static inline void step_excitation(step_t *step, float *target)
{
    *target = step->initial +
              (step->count >= step->time ? step->amplitude : 0.0f);

    if (step->count < step->time) {
        ++step->count;
    }
}