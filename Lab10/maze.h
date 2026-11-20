// Maze solving logic (handout: "Maze Solver"). No hardware access, so it
// can be tested on a PC.
//
// While exploring, the robot follows the left-hand rule at every decision
// point: left if it can, else straight, else right, else U-turn. Each
// decision is saved as one letter:
//
//   L = left, S = straight, R = right, U = U-turn at a dead end
//
// A plain left or right corner (only one way to go) is not a decision
// point, so it is turned but not saved.
//
// Path reduction: a "U" means the robot went into a dead end and came back
// out, so the three letters around it ("xUy") can be replaced by the one
// turn that goes straight from where x started to where y ended. Adding up
// the turn angles (L = 270, S = 0, R = 90, U = 180 degrees clockwise) gives
// that turn:
//
//   LUL -> S    LUS -> R    SUL -> R    LUR -> U    SUS -> U    RUL -> U
//
// Doing this every time a letter is saved (the handout's "multiple passes")
// leaves the route with no dead ends once the finish is found, e.g. the
// handout's example L-L-L-U-L becomes L-L-S.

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

// The wall-follower choice: left-hand rule if left_hand is 1, else
// right-hand rule.
char maze_choose(const maze_options_t *o, uint8_t left_hand);

// 1 if turn is one of the ways open in o (U is always possible).
uint8_t maze_turn_open(const maze_options_t *o, char turn);

// 1 if o is a decision point: a dead end or more than one way to go. A
// plain corner (one way) is not.
uint8_t maze_is_decision(const maze_options_t *o);

// Empty the path.
void maze_path_reset(maze_path_t *p);

// Save a decision and shorten any dead end it closes. Returns 0 if the
// path is full (the turn is not added).
uint8_t maze_path_add(maze_path_t *p, char turn);

#endif // MAZE_H
