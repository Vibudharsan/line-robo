#include "CourseMap.h"
#include "Settings.h"
#include <string.h>

namespace {
constexpr uint16_t inf = UINT16_MAX;
constexpr uint8_t order[] = {Straight, Left, Right, Back};
constexpr uint8_t exploreOrder[] = {Left, Straight, Right, Back};
constexpr int8_t dx[] = {0, 1, 0, -1}, dy[] = {1, 0, -1, 0};
uint16_t difference(int a, int b) { return a >= b ? a-b : b-a; }
uint16_t turnCost(uint8_t change) {
  return change == Straight ? 0 : change == Back ? aboutTurnCs : quarterTurnCs;
}
}

void CourseMap::addNode(int16_t x, int16_t y, uint8_t exits) {
  Node &n = nodes[count++];
  n.x = x;
  n.y = y;
  n.exits = exits;
  memset(n.next, unknown, sizeof(n.next));
  memset(n.cm, 0, sizeof(n.cm));
}

void CourseMap::reset() {
  count = current = heading = 0;
  goal = unknown;
  visiblePorts=1U << Straight;
  addNode(0, 0, 1U << Straight);
}

bool CourseMap::arrive(uint8_t exits, uint16_t length, bool finish) {
  if (length == 0 || length > 255) return false;
  Node &from = nodes[current];
  if (!(from.exits & (1U << heading))) return false;
  const uint8_t reverse = (heading + Back) & 3;
  uint8_t ports = 1U << reverse;
  for (uint8_t d = 0; d < 4; ++d)
    if (exits & (1U << d)) ports |= 1U << ((heading + d) & 3);
  uint8_t dest = from.next[heading];
  if (dest != unknown) {
    // Returning down a known corridor is a stronger fix than dead reckoning.
    // A length far from the stored one means a junction was missed or invented.
    // Allow more travel error on an independently matching junction. A new
    // exit pattern still has to satisfy the original, tighter distance gate.
    const uint8_t stored = from.cm[heading];
    const bool fromDeadEnd = current != 0 && (from.exits & (from.exits - 1)) == 0;
    const uint16_t tolerance = nearJunctionCm + (fromDeadEnd ? 8U : 0U) +
        (ports==nodes[dest].exits ? stored/2U : stored/4U);
    if ((finish && dest != goal) || (!finish && dest == goal) || nodes[dest].next[reverse] != current ||
        difference(length, stored) > tolerance)
      return false;
    // A side exit missed on one pass is still an exit, so exits only accumulate.
    nodes[dest].exits |= ports;
    length = (length + from.cm[heading] + 1U)/2;
  } else {
    if (finish && goal != unknown) return false;   // one box, reached by one corridor
    const int16_t x = from.x + dx[heading]*int(length);
    const int16_t y = from.y + dy[heading]*int(length);
    // Close a loop at the nearest junction that could have this entrance. The
    // closing error builds up only around the loop itself: the mapped distance
    // back to the candidate plus this corridor. A junction whose matching side
    // already leads elsewhere cannot be this one. The finish is never an old
    // junction, and neither is a dead end (it has no other side to arrive from).
    const bool fresh = finish || (exits & ~(1U << Back)) == 0;
    uint16_t loop[capacity];
    if (!fresh) distances(loop, current);
    uint16_t best = UINT16_MAX;
    for (uint8_t i = 0; i < count && !fresh; ++i) {
      if (i == 0 || i == goal || i == current || loop[i] == inf) continue;
      const Node &n = nodes[i];
      // An earlier dead end has only its return port. A later, nearby corner
      // cannot enter it through a second port, even when drift tolerances overlap.
      if ((n.exits & (n.exits-1)) == 0) continue;
      if (n.next[reverse] != unknown) continue;
      uint32_t tolerance = nearJunctionCm + ((uint32_t(loop[i]) + length)*odometryDriftPct + 99U)/100U;
      if (tolerance > maxMatchCm) tolerance = maxMatchCm;
      uint16_t ex = difference(x,n.x), ey = difference(y,n.y);
      if (ex > tolerance || ey > tolerance) continue;
      // Each exit seen on only one of the two visits counts as a few cm of distance.
      uint8_t mismatch = n.exits ^ ports;
      uint16_t score = ex + ey;
      for (; mismatch; mismatch &= mismatch - 1) score += unseenEntryPenaltyCm;
      if (score < best) { best = score; dest = i; }
    }
    if (dest == unknown) {
      if (count == capacity) return false;
      dest = count;
      addNode(x, y, ports);
    } else {
      nodes[dest].exits |= ports;
    }
    from.next[heading] = dest;
    nodes[dest].next[reverse] = current;
  }
  from.cm[heading] = nodes[dest].cm[reverse] = uint8_t(length);
  visiblePorts=ports;
  current = dest;
  if (finish) goal = dest;
  // An exit recorded on an earlier visit, still unexplored, and not seen on this
  // arrival may never have existed (glare, a tape joint, a mark beside the line).
  // The search only takes exits it can see now, so such an exit would otherwise
  // keep drawing the bot back here for ever. Its cm slot is unused until the exit
  // is explored: count the misses there and retire the exit after the second.
  Node &here = nodes[dest];
  for (uint8_t d = 0; d < 4; ++d) {
    const uint8_t bit = 1U << d;
    if (here.next[d] != unknown) continue;
    // A direction a turn has already proved empty stays struck off, however
    // often a mark beside the line makes it look like an exit again.
    if (here.cm[d] == rejected) { here.exits &= ~bit; visiblePorts &= ~bit; continue; }
    if (!(here.exits & bit)) continue;
    if (ports & bit) here.cm[d] = 0;
    else if (++here.cm[d] >= 2) { here.exits &= ~bit; here.cm[d] = 0; }
  }
  return true;
}

void CourseMap::rejectTurn(Turn move) {
  Node &n = nodes[current];
  const uint8_t bit = 1U << heading;
  if (n.next[heading] == unknown) {
    n.exits &= ~bit;
    n.cm[heading] = rejected;
    visiblePorts &= ~bit;
  }
  heading = (heading + Back + 4 - move) & 3;
}

bool CourseMap::hasFrontier(uint8_t id) const {
  for (uint8_t d = 0; d < 4; ++d)
    if ((id!=current || (visiblePorts & (1U<<d))) && (nodes[id].exits & (1U << d)) && nodes[id].next[d] == unknown) return true;
  return false;
}

bool CourseMap::useful(uint8_t id, const uint16_t *fromStart) const {
  if (!hasFrontier(id)) return false;
  if (goal == unknown) return true;
  // Any shorter route leaves the known map first at some unexplored exit, and the
  // known part up to that junction is at least fromStart[id] long.
  uint32_t bound = uint32_t(fromStart[id]) + difference(nodes[id].x, nodes[goal].x) +
                   difference(nodes[id].y, nodes[goal].y) + nearJunctionCm;
  return fromStart[id] != inf && bound < fromStart[goal];
}

bool CourseMap::worthExploring() const {
  if (goal == unknown) return true;
  uint16_t fromStart[capacity];
  distances(fromStart, 0);
  for (uint8_t i = 0; i < count; ++i)
    if (useful(i, fromStart)) return true;
  return false;
}

uint16_t CourseMap::cmToGoal() const {
  if (goal == unknown) return inf;
  uint16_t dist[capacity];
  distances(dist, goal);
  return dist[current];
}

void CourseMap::distances(uint16_t *dist, uint8_t source, const uint16_t *fromStart) const {
  uint8_t used[(capacity+7)/8] = {};
  for (uint8_t i = 0; i < count; ++i)
    dist[i] = (source == unknown ? useful(i, fromStart) : i == source) ? 0 : inf;
  while (true) {
    uint8_t u = unknown;
    uint16_t best = inf;
    for (uint8_t i = 0; i < count; ++i) {
      if (!(used[i/8] & (1U << (i%8))) && dist[i] < best) { best = dist[i]; u = i; }
    }
    if (u == unknown) return;
    used[u/8] |= 1U << (u%8);
    for (uint8_t d = 0; d < 4; ++d) {
      uint8_t v = nodes[u].next[d];
      if (v == unknown) continue;
      uint16_t via = best + nodes[u].cm[d];
      if (via < dist[v]) dist[v] = via;
    }
  }
}

// Keep the search and planning workspaces on separate, short-lived
// stack frames on the 2 KB Nano, including with link-time optimisation.
__attribute__((noinline)) bool CourseMap::explore(Turn &move, bool headHome) const {
  const Node &n = nodes[current];
  uint16_t fromStart[capacity] = {}, dist[capacity];
  bool home = false;
  if (goal != unknown) {
    distances(fromStart, 0);
    home = true;
    for (uint8_t i = 0; i < count && home && !headHome; ++i)
      if (useful(i, fromStart)) home = false;
  }
  if (!home && useful(current, fromStart)) {
    for (uint8_t relative : exploreOrder) {
      uint8_t d = (heading + relative) & 3;
      if ((visiblePorts & (1U << d)) && n.next[d] == unknown) {
        move = Turn(relative);
        return true;
      }
    }
  }
  if (home) distances(dist, goal);
  else distances(dist, unknown, fromStart);
  if (dist[current] == inf) return false;
  uint8_t bestRel = unknown;
  uint32_t bestCost = UINT32_MAX;
  for (uint8_t relative : order) {
    uint8_t d = (heading + relative) & 3, v = n.next[d];
    if ((visiblePorts & (1U << d)) && v != unknown && dist[v] < dist[current]) {
      // Strictly decreasing dist[v] guarantees no cycles while avoiding slow U-turns.
      uint32_t cost = uint32_t(n.cm[d] + dist[v]) * learnCsPerCm + turnCost(relative);
      if (cost < bestCost) {
        bestCost = cost;
        bestRel = relative;
      }
    }
  }
  if (bestRel != unknown) {
    move = Turn(bestRel);
    return true;
  }
  return false;
}

__attribute__((noinline)) bool CourseMap::plan(Route &out, bool shortestFirst, uint8_t *legCm) const {
  // One byte per junction holds the four relative turns, one for each arrival
  // heading. Following these turns gives the time to goal without a large
  // node-by-heading cost table on the Nano stack.
  uint16_t cm[capacity];
  uint8_t policy[capacity] = {};
  uint8_t done[(capacity+7)/8] = {};
  distances(cm, current);
  if (cm[0] == inf) return false;
  auto remaining = [&](uint8_t u, uint8_t h) -> uint32_t {
    uint32_t cost = 0;
    while (u != current) {
      const uint8_t rel = (policy[u] >> (2*h)) & 3;
      h = (h + rel) & 3;
      cost += uint32_t(nodes[u].cm[h])*replayCsPerCm + turnCost(rel);
      u = nodes[u].next[h];
    }
    return cost;
  };
  auto improve = [&](uint8_t u, bool shortest) -> bool {
    uint32_t via[4];
    for (uint8_t d=0; d<4; ++d) {
      const uint8_t v = nodes[u].next[d];
      via[d] = UINT32_MAX;
      if (v == unknown || (shortest && cm[u] != cm[v]+nodes[u].cm[d])) continue;
      via[d] = uint32_t(nodes[u].cm[d])*replayCsPerCm + remaining(v,d);
    }
    bool changed = false;
    for (uint8_t h=0; h<4; ++h) {
      const uint8_t shift = 2*h;
      uint8_t bestRel = (policy[u] >> shift) & 3;
      uint32_t best = shortest ? UINT32_MAX : remaining(u,h);
      for (uint8_t rel : order) {
        const uint32_t next = via[(h+rel)&3];
        if (next != UINT32_MAX && next+turnCost(rel)<best) {
          best = next+turnCost(rel);
          bestRel = rel;
        }
      }
      const uint8_t packed = (policy[u] & ~(3U<<shift)) | (bestRel<<shift);
      changed |= packed != policy[u];
      policy[u] = packed;
    }
    return changed;
  };
  // Shortest corridors strictly decrease distance. Process their destinations
  // first so every candidate already has a complete route to the goal.
  for (;;) {
    uint8_t u = unknown;
    uint16_t best = inf;
    for (uint8_t i=0; i<count; ++i) {
      if (!(done[i/8] & (1U<<(i%8))) && cm[i]<best) { best=cm[i]; u=i; }
    }
    if (u == unknown) break;
    done[u/8] |= 1U<<(u%8);
    if (u != current) improve(u,true);
  }
  if (!shortestFirst) {
    // Start with a valid route for every heading. A strictly cheaper change
    // cannot introduce a cycle because every corridor has positive cost.
    bool changed;
    do {
      changed = false;
      for (uint8_t u=0; u<count; ++u)
        if (u!=current && cm[u]!=inf) changed |= improve(u,false);
    } while (changed);
  }
  uint8_t sequence[(capacity+3)/4] = {};
  uint8_t length=0, h=0, u=0;
  while (u!=current) {
    const uint8_t rel = (policy[u] >> (2*h)) & 3;
    h = (h+rel)&3;
    if (u!=0 || length!=0) {
      if (length==capacity) return false;
      sequence[length/4] |= rel << (2*(length%4));
      ++length;
    }
    if (legCm && length<capacity) legCm[length] = nodes[u].cm[h];
    u = nodes[u].next[h];
  }
  memcpy(out.packed,sequence,(length+3)/4);
  out.length = length;
  return true;
}
