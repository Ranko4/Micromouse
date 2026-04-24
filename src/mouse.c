/*
 * mouse.c
 * mouse state management and movement primitives
 * 
 * on the real robot these functions interface with the motor
 * drivers through PWM. in simulation they just update coordinates
 */

#include "micromouse.h"

void mouse_init(Mouse *m) {
    m->row = START_ROW;
    m->col = START_COL;
    m->facing = DIR_NORTH;
    m->has_reached_goal = false;
    m->steps_taken = 0;
}

void mouse_move_forward(Mouse *m) {
    // move one cell in the direction we're facing
    // doesn't check for walls — caller is responsible for that
    // (yeah i know that's bad practice but the caller always checks)
    switch (m->facing) {
        case DIR_NORTH: m->row++; break;
        case DIR_EAST:  m->col++; break;
        case DIR_SOUTH: m->row--; break;
        case DIR_WEST:  m->col--; break;
    }
    m->steps_taken++;
}

void mouse_turn_left(Mouse *m) {
    // counter-clockwise
    m->facing = (Direction)((m->facing + 3) % 4);
}

void mouse_turn_right(Mouse *m) {
    // clockwise
    m->facing = (Direction)((m->facing + 1) % 4);
}

void mouse_turn_around(Mouse *m) {
    m->facing = (Direction)((m->facing + 2) % 4);
}
