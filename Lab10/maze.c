#include "maze.h"

char maze_choose(const maze_options_t *o, uint8_t left_hand)
{
    if (left_hand) {
        if (o->left)     return MAZE_LEFT;
        if (o->straight) return MAZE_STRAIGHT;
        if (o->right)    return MAZE_RIGHT;
    } else {
        if (o->right)    return MAZE_RIGHT;
        if (o->straight) return MAZE_STRAIGHT;
        if (o->left)     return MAZE_LEFT;
    }
    return MAZE_UTURN;
}

uint8_t maze_turn_open(const maze_options_t *o, char turn)
{
    switch (turn) {
    case MAZE_LEFT:     return o->left;
    case MAZE_STRAIGHT: return o->straight;
    case MAZE_RIGHT:    return o->right;
    case MAZE_UTURN:    return 1;
    default:            return 0;
    }
}

uint8_t maze_is_decision(const maze_options_t *o)
{
    return o->left + o->straight + o->right != 1;
}

void maze_path_reset(maze_path_t *p)
{
    p->length = 0;
    p->turns[0] = '\0';
}

// Clockwise angle of a turn in degrees
static uint16_t turn_angle(char turn)
{
    switch (turn) {
    case MAZE_RIGHT: return 90;
    case MAZE_UTURN: return 180;
    case MAZE_LEFT:  return 270;
    default:         return 0;
    }
}

static char angle_turn(uint16_t angle)
{
    switch (angle % 360) {
    case 90:  return MAZE_RIGHT;
    case 180: return MAZE_UTURN;
    case 270: return MAZE_LEFT;
    default:  return MAZE_STRAIGHT;
    }
}

uint8_t maze_path_add(maze_path_t *p, char turn)
{
    if (p->length >= MAZE_PATH_MAX)
        return 0;

    p->turns[p->length++] = turn;

    // Replace "xUy" at the end with one turn
    while (p->length >= 3 && p->turns[p->length - 2] == MAZE_UTURN) {
        uint16_t total = turn_angle(p->turns[p->length - 3])
                       + turn_angle(p->turns[p->length - 2])
                       + turn_angle(p->turns[p->length - 1]);
        p->length -= 2;
        p->turns[p->length - 1] = angle_turn(total);
    }

    p->turns[p->length] = '\0';
    return 1;
}
