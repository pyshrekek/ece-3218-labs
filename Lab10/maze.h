#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>

#define MAZE_LEFT      'L'
#define MAZE_STRAIGHT  'S'
#define MAZE_RIGHT     'R'
#define MAZE_UTURN     'U'

// Most turns the path can hold (after shortening)
#define MAZE_PATH_MAX  64

// Which ways the robot can go from an intersection
typedef struct {
    uint8_t left;
    uint8_t straight;
    uint8_t right;
    uint8_t finish;     // standing on the finish area
} maze_options_t;

typedef struct {
    char    turns[MAZE_PATH_MAX + 1];   // letters, '\0' terminated
    uint8_t length;
} maze_path_t;

// Left-hand rule if left_hand is 1, else right-hand rule
char maze_choose(const maze_options_t *o, uint8_t left_hand);

// 1 if turn is open in o (U is always open)
uint8_t maze_turn_open(const maze_options_t *o, char turn);

// 1 for a dead end or more than one way to go, 0 for a plain corner
uint8_t maze_is_decision(const maze_options_t *o);

void maze_path_reset(maze_path_t *p);

// Save a decision and remove any dead end it closes, returns 0 if full
uint8_t maze_path_add(maze_path_t *p, char turn);

#endif
