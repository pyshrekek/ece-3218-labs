// Maze solving logic. No hardware access, so it can be tested on a PC.
//
// While exploring, the robot follows the wall-follower rule at every
// intersection (left hand: left if it can, else straight, else right, else
// turn back) and records each choice as one letter:
//
//   L = left, S = straight, R = right, B = back (U-turn at a dead end)
//
// A "B" means the robot went into a dead end and came back out, so the
// three letters around it ("xBy") can be replaced by the one turn that goes
// straight from where x started to where y ended. Adding up the turn angles
// (L = 270, S = 0, R = 90, B = 180 degrees clockwise) gives that turn:
//
//   LBL -> S    LBS -> R    SBL -> R    LBR -> B    SBS -> B    RBL -> B
//
// Doing this every time a letter is added leaves the direct route from the
// start to the finish once the finish is found.

#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>

#define MAZE_LEFT      'L'
#define MAZE_STRAIGHT  'S'
#define MAZE_RIGHT     'R'
#define MAZE_BACK      'B'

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

// 1 if turn is one of the ways open in o (B is always possible).
uint8_t maze_turn_open(const maze_options_t *o, char turn);

// Empty the path.
void maze_path_reset(maze_path_t *p);

// Add a turn and shorten any dead end it closes. Returns 0 if the path is
// full (the turn is not added).
uint8_t maze_path_add(maze_path_t *p, char turn);

#endif // MAZE_H
