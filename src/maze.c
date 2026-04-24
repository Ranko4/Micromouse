/*
 * maze.c
 * maze data structure and utilities
 * 
 * the print function was supposed to be temporary for debugging
 * but it ended up being the most useful thing in this whole project
 */

#include <stdio.h>
#include <string.h>
#include "micromouse.h"

void maze_init(Maze *m) {
    // zero everything out
    memset(m->walls, 0, sizeof(m->walls));
    memset(m->flood, 0xFF, sizeof(m->flood));  // 0xFF = unvisited/max distance
    memset(m->visited, false, sizeof(m->visited));

    // set the outer boundary walls
    // forgot to do this once and the flood fill thought it could
    // walk off the edge of the maze lmao
    for (int i = 0; i < MAZE_SIZE; i++) {
        m->walls[MAZE_SIZE - 1][i] |= WALL_NORTH;  // top row
        m->walls[0][i]             |= WALL_SOUTH;   // bottom row
        m->walls[i][0]             |= WALL_WEST;    // left column
        m->walls[i][MAZE_SIZE - 1] |= WALL_EAST;    // right column
    }

    // starting cell always has walls on 3 sides (open to the north)
    // this is standard for IEEE micromouse
    m->walls[START_ROW][START_COL] |= WALL_SOUTH | WALL_WEST;
    // east wall on start cell depends on the maze but usually there
}

void maze_set_wall(Maze *m, uint8_t row, uint8_t col, uint8_t wall_flag) {
    if (row >= MAZE_SIZE || col >= MAZE_SIZE) return;
    
    m->walls[row][col] |= wall_flag;

    // walls are shared between adjacent cells
    // so if cell (2,3) has a north wall, cell (3,3) has a south wall
    // this caused SO many bugs before i figured it out
    if ((wall_flag & WALL_NORTH) && row < MAZE_SIZE - 1) {
        m->walls[row + 1][col] |= WALL_SOUTH;
    }
    if ((wall_flag & WALL_SOUTH) && row > 0) {
        m->walls[row - 1][col] |= WALL_NORTH;
    }
    if ((wall_flag & WALL_EAST) && col < MAZE_SIZE - 1) {
        m->walls[row][col + 1] |= WALL_WEST;
    }
    if ((wall_flag & WALL_WEST) && col > 0) {
        m->walls[row][col - 1] |= WALL_EAST;
    }
}

bool maze_has_wall(Maze *m, uint8_t row, uint8_t col, uint8_t wall_flag) {
    if (row >= MAZE_SIZE || col >= MAZE_SIZE) return true;  // out of bounds = wall
    return (m->walls[row][col] & wall_flag) != 0;
}

bool maze_is_goal(uint8_t row, uint8_t col) {
    return (row >= GOAL_ROW_MIN && row <= GOAL_ROW_MAX &&
            col >= GOAL_COL_MIN && col <= GOAL_COL_MAX);
}

// prints the maze to terminal with ascii art
// M = mouse position, G = goal cells, numbers = flood values
// this is ugly but it works and i use it constantly for debugging
void maze_print(Maze *m, Mouse *mouse) {
    printf("\n");
    
    // print top to bottom (row MAZE_SIZE-1 is top)
    for (int row = MAZE_SIZE - 1; row >= 0; row--) {
        // top walls
        for (int col = 0; col < MAZE_SIZE; col++) {
            printf("+");
            if (maze_has_wall(m, row, col, WALL_NORTH)) {
                printf("---");
            } else {
                printf("   ");
            }
        }
        printf("+\n");

        // cell contents + side walls
        for (int col = 0; col < MAZE_SIZE; col++) {
            if (maze_has_wall(m, row, col, WALL_WEST)) {
                printf("|");
            } else {
                printf(" ");
            }

            // what to show inside the cell
            if (mouse && mouse->row == row && mouse->col == col) {
                // show mouse with direction arrow
                char arrows[] = {'^', '>', 'v', '<'};
                printf(" %c ", arrows[mouse->facing]);
            } else if (maze_is_goal(row, col)) {
                printf(" G ");
            } else if (m->flood[row][col] < 0xFF) {
                printf("%3d", m->flood[row][col]);
            } else {
                printf("   ");
            }
        }
        // rightmost wall
        if (maze_has_wall(m, row, MAZE_SIZE - 1, WALL_EAST)) {
            printf("|");
        } else {
            printf(" ");
        }
        printf("\n");
    }

    // bottom border
    for (int col = 0; col < MAZE_SIZE; col++) {
        printf("+---");
    }
    printf("+\n\n");
}
