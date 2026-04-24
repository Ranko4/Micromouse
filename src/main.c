/*
 * main.c
 * micromouse simulation / test driver
 * 
 * generates a random maze, runs the mouse through it,
 * and prints the result. mostly used for testing algorithms
 * before flashing to the actual robot
 * 
 * usage: gcc -o micromouse *.c && ./micromouse
 */

#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "micromouse.h"

// ── random maze generation ──────────────────────────────────────────
// uses recursive backtracking (basically DFS) to carve paths
// the result is a "perfect" maze (exactly one path between any two cells)
// then we remove a few extra walls to make it more interesting

static void generate_maze(Maze *m) {
    // start with all internal walls present
    for (int r = 0; r < MAZE_SIZE; r++) {
        for (int c = 0; c < MAZE_SIZE; c++) {
            m->walls[r][c] = WALL_NORTH | WALL_EAST | WALL_SOUTH | WALL_WEST;
        }
    }

    // re-init boundary walls (maze_init sets some of these but
    // we just overwrote everything, so do it again)
    // yes this is redundant. no i don't care
    
    bool carved[MAZE_SIZE][MAZE_SIZE];
    for (int r = 0; r < MAZE_SIZE; r++)
        for (int c = 0; c < MAZE_SIZE; c++)
            carved[r][c] = false;

    // stack for recursive backtracking
    int sr[TOTAL_CELLS], sc[TOTAL_CELLS];
    int top = 0;
    sr[0] = 0;
    sc[0] = 0;
    carved[0][0] = true;

    int dr[] = { 1, 0, -1, 0 };
    int dc[] = { 0, 1, 0, -1 };
    uint8_t wall_fwd[] = { WALL_NORTH, WALL_EAST, WALL_SOUTH, WALL_WEST };
    uint8_t wall_rev[] = { WALL_SOUTH, WALL_WEST, WALL_NORTH, WALL_EAST };

    while (top >= 0) {
        int r = sr[top];
        int c = sc[top];

        // find uncarved neighbors
        int neighbors[4];
        int ncount = 0;
        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];
            if (nr >= 0 && nr < MAZE_SIZE && nc >= 0 && nc < MAZE_SIZE && !carved[nr][nc]) {
                neighbors[ncount++] = d;
            }
        }

        if (ncount > 0) {
            // pick a random uncarved neighbor
            int chosen = neighbors[rand() % ncount];
            int nr = r + dr[chosen];
            int nc = c + dc[chosen];

            // remove wall between current and neighbor
            m->walls[r][c] &= ~wall_fwd[chosen];
            m->walls[nr][nc] &= ~wall_rev[chosen];

            carved[nr][nc] = true;
            top++;
            sr[top] = nr;
            sc[top] = nc;
        } else {
            top--;  // backtrack
        }
    }

    // remove a few random walls to create multiple paths
    // makes the maze more realistic (competition mazes aren't perfect)
    int walls_to_remove = MAZE_SIZE;  // arbitrary, seemed about right
    for (int i = 0; i < walls_to_remove; i++) {
        int r = 1 + rand() % (MAZE_SIZE - 2);
        int c = 1 + rand() % (MAZE_SIZE - 2);
        int d = rand() % 4;
        int nr = r + dr[d];
        int nc = c + dc[d];
        if (nr > 0 && nr < MAZE_SIZE - 1 && nc > 0 && nc < MAZE_SIZE - 1) {
            m->walls[r][c] &= ~wall_fwd[d];
            m->walls[nr][nc] &= ~wall_rev[d];
        }
    }

    // make sure the goal area is accessible (remove internal walls)
    for (int r = GOAL_ROW_MIN; r <= GOAL_ROW_MAX; r++) {
        for (int c = GOAL_COL_MIN; c <= GOAL_COL_MAX; c++) {
            if (r < GOAL_ROW_MAX) {
                m->walls[r][c] &= ~WALL_NORTH;
                m->walls[r + 1][c] &= ~WALL_SOUTH;
            }
            if (c < GOAL_COL_MAX) {
                m->walls[r][c] &= ~WALL_EAST;
                m->walls[r][c + 1] &= ~WALL_WEST;
            }
        }
    }
}


// ── simulation ──────────────────────────────────────────────────────

static void run_floodfill_solve(Maze *m) {
    Mouse mouse;
    mouse_init(&mouse);

    printf("\n=== FLOOD FILL SOLVE ===\n");
    
    flood_fill(m);
    
    int max_steps = TOTAL_CELLS * 2;  // safety limit
    int step = 0;
    
    while (!maze_is_goal(mouse.row, mouse.col) && step < max_steps) {
        Direction next = flood_next_move(m, &mouse);
        mouse.facing = next;
        mouse_move_forward(&mouse);
        step++;
    }

    if (maze_is_goal(mouse.row, mouse.col)) {
        printf("reached goal in %d steps!\n", step);
        mouse.has_reached_goal = true;
    } else {
        printf("failed to reach goal after %d steps :(\n", step);
    }

    maze_print(m, &mouse);
}


int main(void) {
    srand((unsigned int)time(NULL));

    Maze maze;
    maze_init(&maze);
    
    printf("generating random %dx%d maze...\n", MAZE_SIZE, MAZE_SIZE);
    generate_maze(&maze);

    printf("\ninitial maze:\n");
    Mouse temp_mouse;
    mouse_init(&temp_mouse);
    maze_print(&maze, &temp_mouse);

    run_floodfill_solve(&maze);

    // also test PID initialization just to make sure it doesn't crash
    printf("\n=== PID TEST ===\n");
    PIDController steering;
    pid_init(&steering, 2.5f, 0.1f, 0.8f);
    pid_set_limits(&steering, -255.0f, 255.0f);

    // simulate a few PID steps with fake sensor error
    float errors[] = { 10.0f, 8.0f, 5.0f, 2.0f, -1.0f, -3.0f, -2.0f, 0.5f };
    int num_errors = sizeof(errors) / sizeof(errors[0]);
    
    printf("simulating steering correction:\n");
    for (int i = 0; i < num_errors; i++) {
        float output = pid_compute(&steering, 0.0f, errors[i], 0.001f);
        printf("  error: %6.2f → correction: %7.2f\n", errors[i], output);
    }

    printf("\ndone!\n");
    return 0;
}
