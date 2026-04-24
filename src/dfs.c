/*
 * dfs.c
 * depth-first search for maze exploration
 * 
 * used during the initial exploration phase before we have
 * full wall data. the mouse wanders around discovering walls
 * and once it's seen enough of the maze we switch to flood fill
 * for the optimal speed run
 * 
 * dfs isn't the fastest way to explore but it guarantees we
 * visit every reachable cell eventually, which is what we want
 */

#include <string.h>
#include <stdio.h>
#include "micromouse.h"

// direction offsets (same as floodfill.c, should probably put these
// in a shared place but copy-paste was faster)
static const int row_off[] = { 1, 0, -1, 0 };
static const int col_off[] = { 0, 1, 0, -1 };
static const uint8_t dir_wall[] = {
    WALL_NORTH, WALL_EAST, WALL_SOUTH, WALL_WEST
};

// opposite direction lookup
// i keep forgetting which index is which so this helps
static const Direction opposite[] = {
    DIR_SOUTH,  // opposite of NORTH
    DIR_WEST,   // opposite of EAST
    DIR_NORTH,  // opposite of SOUTH
    DIR_EAST    // opposite of WEST
};

// stack for DFS backtracking
// using arrays because malloc on an stm32 is asking for trouble
static uint8_t stack_rows[TOTAL_CELLS];
static uint8_t stack_cols[TOTAL_CELLS];
static int stack_top = -1;

static void stack_push(uint8_t r, uint8_t c) {
    stack_top++;
    stack_rows[stack_top] = r;
    stack_cols[stack_top] = c;
}

static void stack_pop(uint8_t *r, uint8_t *c) {
    *r = stack_rows[stack_top];
    *c = stack_cols[stack_top];
    stack_top--;
}

static bool stack_empty(void) {
    return stack_top < 0;
}


void dfs_explore(Maze *m, Mouse *mouse) {
    /*
     * one step of DFS exploration
     * called repeatedly as the mouse moves through the maze
     * 
     * algorithm:
     * 1. mark current cell as visited
     * 2. look for unvisited accessible neighbors
     * 3. if found: push current to stack, move there
     * 4. if not: pop from stack (backtrack)
     * 
     * this is the textbook version. nothing clever here
     * tried adding heuristics to prefer cells closer to the goal
     * but it actually made exploration slower in most mazes
     */
    
    uint8_t row = mouse->row;
    uint8_t col = mouse->col;
    
    m->visited[row][col] = true;

    // look for an unvisited neighbor we can reach
    // check all 4 directions
    bool found_unvisited = false;
    
    for (int d = 0; d < 4; d++) {
        // try forward first, then right, left, back
        // this gives a slight right-wall-following bias which
        // tends to work well in IEEE competition mazes
        int dir = (mouse->facing + d) % 4;
        
        if (m->walls[row][col] & dir_wall[dir]) continue;  // wall blocking

        int nr = row + row_off[dir];
        int nc = col + col_off[dir];

        if (nr < 0 || nr >= MAZE_SIZE || nc < 0 || nc >= MAZE_SIZE) continue;

        if (!m->visited[nr][nc]) {
            // found somewhere new! push current cell and go there
            stack_push(row, col);
            
            // update mouse direction and position
            mouse->facing = (Direction)dir;
            mouse->row = nr;
            mouse->col = nc;
            mouse->steps_taken++;
            
            found_unvisited = true;
            break;  // only move to one cell per step
        }
    }

    if (!found_unvisited) {
        // dead end or all neighbors visited — backtrack
        if (!stack_empty()) {
            uint8_t prev_r, prev_c;
            stack_pop(&prev_r, &prev_c);

            // figure out which direction to face for the backtrack move
            int dr = (int)prev_r - (int)row;
            int dc = (int)prev_c - (int)col;
            
            // this is kinda ugly but it works
            if (dr == 1)       mouse->facing = DIR_NORTH;
            else if (dr == -1) mouse->facing = DIR_SOUTH;
            else if (dc == 1)  mouse->facing = DIR_EAST;
            else if (dc == -1) mouse->facing = DIR_WEST;

            mouse->row = prev_r;
            mouse->col = prev_c;
            mouse->steps_taken++;
        }
        // if stack is empty, exploration is complete
    }
}


bool dfs_find_path(Maze *m, uint8_t sr, uint8_t sc, uint8_t er, uint8_t ec,
                   uint8_t *path_rows, uint8_t *path_cols, int *path_len) {
    /*
     * find a path from (sr,sc) to (er,ec) using DFS
     * stores the path in the provided arrays
     * returns true if a path was found
     * 
     * this isn't guaranteed to find the SHORTEST path
     * (that's what flood fill is for) but it's useful for
     * checking if a path exists at all
     * 
     * WARNING: modifies the visited array, call maze_init first
     * if you need clean visited state. learned this one the hard way
     * when paths kept failing after the first call
     */
    
    bool local_visited[MAZE_SIZE][MAZE_SIZE];
    memset(local_visited, false, sizeof(local_visited));
    
    // using a separate stack for this function so it doesn't
    // mess up the exploration stack
    uint8_t s_rows[TOTAL_CELLS];
    uint8_t s_cols[TOTAL_CELLS];
    int s_top = -1;
    
    // parent tracking for path reconstruction
    // stores the direction we came FROM to reach each cell
    int8_t parent_dir[MAZE_SIZE][MAZE_SIZE];
    memset(parent_dir, -1, sizeof(parent_dir));

    // push start
    s_top++;
    s_rows[s_top] = sr;
    s_cols[s_top] = sc;
    local_visited[sr][sc] = true;

    bool found = false;

    while (s_top >= 0) {
        uint8_t r = s_rows[s_top];
        uint8_t c = s_cols[s_top];
        s_top--;

        if (r == er && c == ec) {
            found = true;
            break;
        }

        for (int d = 0; d < 4; d++) {
            if (m->walls[r][c] & dir_wall[d]) continue;

            int nr = r + row_off[d];
            int nc = c + col_off[d];

            if (nr < 0 || nr >= MAZE_SIZE || nc < 0 || nc >= MAZE_SIZE) continue;
            if (local_visited[nr][nc]) continue;

            local_visited[nr][nc] = true;
            parent_dir[nr][nc] = d;

            s_top++;
            s_rows[s_top] = nr;
            s_cols[s_top] = nc;
        }
    }

    if (!found) {
        *path_len = 0;
        return false;
    }

    // reconstruct path by following parent pointers backwards
    // this gives us the path in reverse so we gotta flip it
    uint8_t temp_r[TOTAL_CELLS], temp_c[TOTAL_CELLS];
    int len = 0;
    
    uint8_t cr = er, cc = ec;
    while (cr != sr || cc != sc) {
        temp_r[len] = cr;
        temp_c[len] = cc;
        len++;

        int d = parent_dir[cr][cc];
        // go backwards (opposite direction)
        cr = cr - row_off[d];
        cc = cc - col_off[d];
    }
    temp_r[len] = sr;
    temp_c[len] = sc;
    len++;

    // reverse into output arrays
    *path_len = len;
    for (int i = 0; i < len; i++) {
        path_rows[i] = temp_r[len - 1 - i];
        path_cols[i] = temp_c[len - 1 - i];
    }

    return true;
}
