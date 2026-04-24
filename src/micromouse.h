/*
 * micromouse.h
 * main header for the maze solver
 * 
 * started writing this during winter break and it shows
 * some of these defines are probably unnecessary but i'm
 * too scared to remove them at this point
 */

#ifndef MICROMOUSE_H
#define MICROMOUSE_H

#include <stdint.h>
#include <stdbool.h>

// maze dimensions — IEEE standard is 16x16
// tried 32x32 once and the flood fill took forever on the stm32
#define MAZE_SIZE 16
#define TOTAL_CELLS (MAZE_SIZE * MAZE_SIZE)

// goal cells (center of the maze)
// in a 16x16 maze the goal is the 4 center cells
#define GOAL_ROW_MIN 7
#define GOAL_ROW_MAX 8
#define GOAL_COL_MIN 7
#define GOAL_COL_MAX 8

// starting position (bottom-left corner facing north)
#define START_ROW 0
#define START_COL 0

// wall bitmask — each cell stores which walls exist
// using bit flags so we can pack 4 walls into one byte
#define WALL_NORTH 0x01
#define WALL_EAST  0x02
#define WALL_SOUTH 0x04
#define WALL_WEST  0x08

// directions
typedef enum {
    DIR_NORTH = 0,
    DIR_EAST  = 1,
    DIR_SOUTH = 2,
    DIR_WEST  = 3
} Direction;

// robot state
typedef struct {
    uint8_t row;
    uint8_t col;
    Direction facing;
    bool has_reached_goal;   // set to true on first goal visit
    uint16_t steps_taken;    // for tracking performance
} Mouse;

// the maze itself
typedef struct {
    uint8_t walls[MAZE_SIZE][MAZE_SIZE];       // wall data per cell
    uint8_t flood[MAZE_SIZE][MAZE_SIZE];       // flood fill distances
    bool visited[MAZE_SIZE][MAZE_SIZE];        // which cells we've physically been to
} Maze;

// ── function declarations ──

// maze.c
void maze_init(Maze *m);
void maze_set_wall(Maze *m, uint8_t row, uint8_t col, uint8_t wall_flag);
bool maze_has_wall(Maze *m, uint8_t row, uint8_t col, uint8_t wall_flag);
bool maze_is_goal(uint8_t row, uint8_t col);
void maze_print(Maze *m, Mouse *mouse);

// floodfill.c
void flood_fill(Maze *m);
void flood_fill_to_start(Maze *m);
Direction flood_next_move(Maze *m, Mouse *mouse);

// dfs.c
void dfs_explore(Maze *m, Mouse *mouse);
bool dfs_find_path(Maze *m, uint8_t sr, uint8_t sc, uint8_t er, uint8_t ec, 
                   uint8_t *path_rows, uint8_t *path_cols, int *path_len);

// mouse.c
void mouse_init(Mouse *m);
void mouse_move_forward(Mouse *m);
void mouse_turn_left(Mouse *m);
void mouse_turn_right(Mouse *m);
void mouse_turn_around(Mouse *m);

// pid.c — motor control stuff
typedef struct {
    float kp;
    float ki;
    float kd;
    float prev_error;
    float integral;
    float output_min;
    float output_max;
    // added these after the robot kept oscillating into walls
    float integral_max;
    float derivative_filter;   // low-pass filter coefficient
    float prev_derivative;
} PIDController;

void pid_init(PIDController *pid, float kp, float ki, float kd);
float pid_compute(PIDController *pid, float setpoint, float measured, float dt);
void pid_reset(PIDController *pid);
void pid_set_limits(PIDController *pid, float min, float max);

// sensors.c
typedef struct {
    uint16_t left_raw;
    uint16_t center_raw;
    uint16_t right_raw;
    float left_dist_mm;     // converted to millimeters
    float center_dist_mm;
    float right_dist_mm;
} SensorReadings;

void sensors_init(void);
SensorReadings sensors_read(void);
bool sensor_wall_left(SensorReadings *s);
bool sensor_wall_front(SensorReadings *s);
bool sensor_wall_right(SensorReadings *s);

#endif
