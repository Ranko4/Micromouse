/*
 * sensors.c
 * IR sensor reading and wall detection
 * 
 * the real version talks to the ADC on the stm32
 * these are stubs for simulation / testing on a laptop
 * 
 * wall detection thresholds were calibrated by taping the
 * robot to a ruler and slowly moving walls closer while
 * recording sensor values. very scientific
 */

#include "micromouse.h"

// detection thresholds in mm
// these change depending on the surface color of the maze walls
// white walls = further detection, black walls = closer
// our practice maze has white walls so these work for that
#define WALL_THRESHOLD_SIDE   85.0f    // mm, for left/right sensors
#define WALL_THRESHOLD_FRONT  100.0f   // mm, front sensor has slightly longer range

// raw ADC to mm conversion coefficients
// these come from a calibration curve (plotted in matlab)
// the relationship is roughly inverse: dist ≈ a / (raw - b)
// not super accurate at long range but we only care about <120mm
#define SENSOR_COEFF_A  12000.0f
#define SENSOR_COEFF_B  20.0f

void sensors_init(void) {
    // in real code this sets up the ADC peripheral, GPIO pins,
    // and the IR LED emitters
    // here it does nothing lol
}

static float raw_to_mm(uint16_t raw) {
    if (raw <= SENSOR_COEFF_B + 1) {
        return 999.0f;  // basically infinity, no wall detected
    }
    float dist = SENSOR_COEFF_A / (float)(raw - SENSOR_COEFF_B);
    return dist;
}

SensorReadings sensors_read(void) {
    SensorReadings s;
    
    // stub values — in real code these come from ADC_Read()
    // returning "no walls" as default
    s.left_raw = 30;
    s.center_raw = 30;
    s.right_raw = 30;
    
    s.left_dist_mm = raw_to_mm(s.left_raw);
    s.center_dist_mm = raw_to_mm(s.center_raw);
    s.right_dist_mm = raw_to_mm(s.right_raw);

    return s;
}

bool sensor_wall_left(SensorReadings *s) {
    return s->left_dist_mm < WALL_THRESHOLD_SIDE;
}

bool sensor_wall_front(SensorReadings *s) {
    return s->center_dist_mm < WALL_THRESHOLD_FRONT;
}

bool sensor_wall_right(SensorReadings *s) {
    return s->right_dist_mm < WALL_THRESHOLD_SIDE;
}
