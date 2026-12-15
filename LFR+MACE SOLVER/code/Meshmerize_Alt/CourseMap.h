#pragma once
#include <stdint.h>
#include "Route.h"

// The start fixes the coordinate frame. Links exist only after a traversal.
class CourseMap {
public:
  static const uint8_t capacity = 48;
  void reset();
  // exits are relative to travel, with bit positions from Turn. Back is implicit.
  // finish: the corridor ended in the box. The first such arrival records the goal;
  // later ones must come back down the known corridor to it.
  bool arrive(uint8_t exits, uint16_t lengthCm, bool finish = false);
  // Next move toward the nearest useful unexplored exit. Once the goal is known an
  // exit is useful only if it could still shorten the best route (known distance
  // from START plus straight-line distance to the goal). With headHome, or when
  // nothing useful is left, the move heads to the goal instead.
  bool explore(Turn &move, bool headHome = false) const;
  bool goalKnown() const { return goal != unknown; }
  bool atGoal() const { return goal != unknown && current == goal; }
  bool worthExploring() const;
  uint16_t cmToGoal() const;        // mapped distance from here to the goal
  // Hint only. Do not mark a port visited without an optical confirmation.
  bool expectsExit(Turn relative) const {
    const uint8_t dest=nodes[current].next[heading];
    return dest!=unknown && (nodes[dest].exits & (1U<<((heading+relative)&3)));
  }
  void depart(Turn move) { heading = (heading + move) & 3; }
  // The quarter turn just departed on found no line and swung round to the
  // corridor the bot arrived by. Strike that exit off for good and face back.
  void rejectTurn(Turn move);
  // On failure the physically travelled fallback route is preserved.
  // Optional legCm receives up to capacity corridor lengths (cm) preceding each move.
  bool plan(Route &out, bool shortestFirst, uint8_t *legCm = nullptr) const;

private:
  static const uint8_t unknown = 255;
  // Stored in the cm slot of an unexplored direction that a turn proved empty.
  static const uint8_t rejected = 255;
  struct Node {
    int16_t x, y;             // estimated centimetres relative to start
    uint8_t exits;            // absolute directions, clockwise from initial heading
    uint8_t next[4], cm[4];   // symmetric links and lengths
  };
  // plan() indexes node*4+heading in uint8_t.
  static_assert(capacity*4 < 255, "CourseMap state index must fit in uint8_t");
  Node nodes[capacity];
  uint8_t count, current, heading, goal, visiblePorts;
  void addNode(int16_t x, int16_t y, uint8_t exits);
  bool hasFrontier(uint8_t id) const;
  bool useful(uint8_t id, const uint16_t *fromStart) const;
  // Dijkstra from one node, or (source == unknown) from every useful frontier.
  void distances(uint16_t *dist, uint8_t source, const uint16_t *fromStart = nullptr) const;
};
