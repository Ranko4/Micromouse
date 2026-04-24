/*
 * floodfill.c
 * flood fill algorithm for maze solving
 * 
 * this is basically BFS but backwards from the goal
 * assigns each cell a "distance" value so the mouse always
 * moves toward lower numbers to reach the center
 * 
 * i watched like 10 youtube videos on this before it clicked
 * the key insight is that you're filling FROM the goal OUTWARD
 */

#include <string.h>
#include "micromouse.h"

// simple queue for BFS
// could use a proper circular buffer but this is fine for 256 cells
// (famous last words)
typedef struct {
    uint8_t rows[TOTAL_CELLS];
    uint8_t cols[TOTAL_CELLS];
    int front;
    int back;
} CellQueue;

static void queue_init(CellQueue *q) {
    q->front = 0;
    q->back = 0;
}

static bool queue_empty(CellQueue *q) {
    return q->front == q->back;
}

static void queue_push(CellQueue *q, uint8_t row, uint8_t col) {
    q->rows[q->back] = row;
    q->cols[q->back] = col;
    q->back++;
    // not checking for overflow because with 256 cells max
    // and a buffer of 256 we should be fine... right?
}

static void queue_pop(CellQueue *q, uint8_t *row, uint8_t *col) {
    *row = q->rows[q->front];
    *col = q->cols[q->front];
    q->front++;
}

// direction offsets: N, E, S, W
// row_delta[DIR_NORTH] = +1 because row 0 is bottom
static const int row_delta[] = { 1, 0, -1, 0 };
static const int col_delta[] = { 0, 1, 0, -1 };

// wall flags corresponding to each direction
static const uint8_t dir_to_wall[] = {
    WALL_NORTH, WALL_EAST, WALL_SOUTH, WALL_WEST
};


void flood_fill(Maze *m) {
    /*
     * standard flood fill — set goal cells to 0, then BFS outward
     * each cell gets distance = parent + 1
     * respects walls (can't flow through them obviously)
     */
    
    CellQueue q;
    queue_init(&q);

    // reset all distances to max
    memset(m->flood, 0xFF, sizeof(m->flood));

    // seed the goal cells with distance 0
    for (int r = GOAL_ROW_MIN; r <= GOAL_ROW_MAX; r++) {
        for (int c = GOAL_COL_MIN; c <= GOAL_COL_MAX; c++) {
            m->flood[r][c] = 0;
            queue_push(&q, r, c);
        }
    }

    // BFS
    while (!queue_empty(&q)) {
        uint8_t row, col;
        queue_pop(&q, &row, &col);

        uint8_t current_dist = m->flood[row][col];

        // check all 4 neighbors
        for (int dir = 0; dir < 4; dir++) {
            // skip if there's a wall in this direction
            if (m->walls[row][col] & dir_to_wall[dir]) {
                continue;
            }

            int nr = row + row_delta[dir];
            int nc = col + col_delta[dir];

            // bounds check
            if (nr < 0 || nr >= MAZE_SIZE || nc < 0 || nc >= MAZE_SIZE) {
                continue;
            }

            // only update if we found a shorter path
            // (in basic flood fill this is always true the first time
            //  but checking anyway because modified flood fill needs it)
            if (m->flood[nr][nc] > current_dist + 1) {
                m->flood[nr][nc] = current_dist + 1;
                queue_push(&q, nr, nc);
            }
        }
    }
}


void flood_fill_to_start(Maze *m) {
    /*
     * same algorithm but targets the start cell instead of goal
     * used for the return trip after reaching the center
     * 
     * could probably refactor flood_fill() to take a target
     * parameter but i wrote this at like 2am and it works so
     * i'm not touching it
     */
    
    CellQueue q;
    queue_init(&q);
    memset(m->flood, 0xFF, sizeof(m->flood));

    // seed start cell
    m->flood[START_ROW][START_COL] = 0;
    queue_push(&q, START_ROW, START_COL);

    while (!queue_empty(&q)) {
        uint8_t row, col;
        queue_pop(&q, &row, &col);
        uint8_t dist = m->flood[row][col];

        for (int dir = 0; dir < 4; dir++) {
            if (m->walls[row][col] & dir_to_wall[dir]) continue;

            int nr = row + row_delta[dir];
            int nc = col + col_delta[dir];

            if (nr < 0 || nr >= MAZE_SIZE || nc < 0 || nc >= MAZE_SIZE) continue;

            if (m->flood[nr][nc] > dist + 1) {
                m->flood[nr][nc] = dist + 1;
                queue_push(&q, nr, nc);
            }
        }
    }
}


Direction flood_next_move(Maze *m, Mouse *mouse) {
    /*
     * decide which direction to move based on flood values
     * picks the accessible neighbor with the lowest distance
     * 
     * if multiple neighbors have the same distance, prefer:
     * 1. the direction we're already facing (no turn needed)
     * 2. left or right (one turn)
     * 3. behind (180 turn)
     * 
     * the preference ordering makes the path smoother which
     * matters a lot when you're trying to go fast
     */
    
    uint8_t row = mouse->row;
    uint8_t col = mouse->col;
    
    uint8_t best_dist = 0xFF;
    Direction best_dir = mouse->facing;  // default to current direction

    // check directions in preference order: forward, left, right, back
    int dir_order[4];
    dir_order[0] = mouse->facing;                    // forward first
    dir_order[1] = (mouse->facing + 1) % 4;          // right
    dir_order[2] = (mouse->facing + 3) % 4;          // left  
    dir_order[3] = (mouse->facing + 2) % 4;          // behind (last resort)

    for (int i = 0; i < 4; i++) {
        int dir = dir_order[i];
        
        // can't go through walls
        if (m->walls[row][col] & dir_to_wall[dir]) continue;

        int nr = row + row_delta[dir];
        int nc = col + col_delta[dir];

        if (nr < 0 || nr >= MAZE_SIZE || nc < 0 || nc >= MAZE_SIZE) continue;

        if (m->flood[nr][nc] < best_dist) {
            best_dist = m->flood[nr][nc];
            best_dir = (Direction)dir;
        }
    }

    return best_dir;
}
