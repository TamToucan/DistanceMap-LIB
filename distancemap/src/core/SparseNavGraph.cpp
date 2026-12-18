#include "SparseNavGraph.hpp"

#include <algorithm>
#include <climits>
#include <queue>

#include "Debug.h"
#include "RandSimple.h"
#include "GridToGraph.hpp"
#include "Router.hpp"

namespace DistanceMap {
namespace Routing {

// Parallel-edge tie-break RNG, shared by every graph in the process.
//
// The stream is deliberately free-running — which edge an agent takes when two
// join the same pair of nodes is a movement choice, and movement is not
// required to reproduce frame-for-frame. What it must NOT be is seeded from the
// wall clock, which is what this used to do
// (`high_resolution_clock::now().time_since_epoch().count()`). That is OS
// entropy inside the simulation layer: banned outright by the host project's
// determinism rule, and it makes any future "replay this fight" impossible.
//
// It is now seeded from the caller's own seed manager via setRngSeed(), so the
// whole process is a pure function of the seed string even though this
// particular stream is never rewound.
static RNG::RandSimple rng(1u);

void SparseNavGraph::setRngSeed(unsigned int seed) { rng.initialise(seed); }

SparseNavGraph::SparseNavGraph() {}

int SparseNavGraph::getEdgeFromNodes(int n1, int n2) const {
  const auto &connections = forwardConnections[n1];
  std::vector<int> edges;
  // Find all the edges between n1 and n2 (max ~4 so FOR is fine)
  for (const auto &nodeEdge : connections) {
    if (nodeEdge.first == n2) {
      edges.push_back(nodeEdge.second);
    }
  }
  switch (edges.size()) {
    case 0: return -1;
    case 1: return edges[0];
    default: {
      return edges[rng.getInt(0, edges.size() - 1)];
    }
  }
}

int SparseNavGraph::getEdgeFromDead(int deadIdx) const {
  auto it = deadendConnection.find(deadIdx);
  return (it != deadendConnection.end()) ? it->second.second : -1;
}

int SparseNavGraph::getNodeZone(int nodeIdx) const {
  return nodeToZone.empty()
             ? -1
             : (nodeIdx < nodeToZone.size() ? nodeToZone[nodeIdx] : -1);
}

const std::vector<int> &SparseNavGraph::getZoneNodes(int zoneId) const {
  static const std::vector<int> empty;
  return zoneToNodes.empty() || zoneId >= zoneToNodes.size()
             ? empty
             : zoneToNodes[zoneId];
}

const std::vector<int> &SparseNavGraph::getZoneEdges(int zoneId) const {
  static const std::vector<int> empty;
  return zoneToEdges.empty() || zoneId >= zoneToEdges.size()
             ? empty
             : zoneToEdges[zoneId];
}

// Helper for A*
struct SearchState {
  int node;
  int via_edge;
  int cost;
  int heuristic;

  bool operator>(const SearchState &other) const {
    return (cost + heuristic) > (other.cost + other.heuristic);
  }
};

std::vector<int> SparseNavGraph::bidirectionalAStarFlexible(
    std::optional<int> sourceNodeIdx, std::optional<int> sourceEdgeIdx,
    std::optional<int> targetNodeIdx, std::optional<int> targetEdgeIdx,
    const std::unordered_set<int> &allowedEdges,
    const std::unordered_set<int> &allowedNodes,
    int costBias, int maxPerturbation) const {
  // Heuristic function
  auto heuristic = [&](int node, bool isForward) {
    if (isForward) {
      if (targetNodeIdx.has_value()) {
        return std::abs(nodePoints[node].first -
                        nodePoints[*targetNodeIdx].first) +
               std::abs(nodePoints[node].second -
                        nodePoints[*targetNodeIdx].second);
      } else if (targetEdgeIdx.has_value()) {
        const auto &[tgtFrom, tgtTo] = edgeFromTos[*targetEdgeIdx];
        auto fromDst =
            std::abs(nodePoints[node].first - nodePoints[tgtFrom].first) +
            std::abs(nodePoints[node].second - nodePoints[tgtFrom].second);
        auto toDst =
            (tgtTo == -1
                 ? fromDst
                 : std::abs(nodePoints[node].first - nodePoints[tgtTo].first) +
                       std::abs(nodePoints[node].second -
                                nodePoints[tgtTo].second));
        return std::min(fromDst, toDst);
      }
    } else {
      if (sourceNodeIdx.has_value()) {
        return std::abs(nodePoints[node].first -
                        nodePoints[*sourceNodeIdx].first) +
               std::abs(nodePoints[node].second -
                        nodePoints[*sourceNodeIdx].second);
      } else if (sourceEdgeIdx.has_value()) {
        const auto &[srcFrom, srcTo] = edgeFromTos[*sourceEdgeIdx];
        auto fromDst =
            std::abs(nodePoints[node].first - nodePoints[srcFrom].first) +
            std::abs(nodePoints[node].second - nodePoints[srcFrom].second);
        auto toDst =
            (srcTo == -1
                 ? fromDst
                 : std::abs(nodePoints[node].first - nodePoints[srcTo].first) +
                       std::abs(nodePoints[node].second -
                                nodePoints[srcTo].second));
        return std::min(fromDst, toDst);
      }
    }
    return 0;
  };

  auto seedForward = [&](auto &q, auto &h) {
    if (sourceNodeIdx.has_value()) {
      q.push({*sourceNodeIdx, -1, 0, h(*sourceNodeIdx, true)});
    } else if (sourceEdgeIdx.has_value()) {
      const auto &[srcFrom, srcTo] = edgeFromTos[*sourceEdgeIdx];
      q.push({srcFrom, -1, 0, h(srcFrom, true)});
      if (srcTo != -1)
        q.push({srcTo, -1, 0, h(srcTo, true)});
    }
  };

  auto seedBackward = [&](auto &q, auto &h) {
    if (targetNodeIdx.has_value()) {
      q.push({*targetNodeIdx, -1, 0, h(*targetNodeIdx, false)});
    } else if (targetEdgeIdx.has_value()) {
      const auto &[tgtFrom, tgtTo] = edgeFromTos[*targetEdgeIdx];
      q.push({tgtFrom, -1, 0, h(tgtFrom, false)});
      if (tgtTo != -1)
        q.push({tgtTo, -1, 0, h(tgtTo, false)});
    }
  };

  // ACTUAL BIDIRECTIONAL A* IMPLEMENTATION
  std::priority_queue<SearchState, std::vector<SearchState>,
                      std::greater<SearchState>>
      forwardQueue;
  std::priority_queue<SearchState, std::vector<SearchState>,
                      std::greater<SearchState>>
      backwardQueue;

  // Data structures for tracking search progress
  std::vector<int> forwardCost(nodePoints.size(), INT_MAX);
  std::vector<int> backwardCost(nodePoints.size(), INT_MAX);
  std::vector<int> forwardParent(nodePoints.size(), -1);
  std::vector<int> backwardParent(nodePoints.size(), -1);
  std::vector<int> forwardParentEdge(nodePoints.size(), -1);
  std::vector<int> backwardParentEdge(nodePoints.size(), -1);

  // Initialize queues
  LOG_DEBUG("AStar: fwd");
  seedForward(forwardQueue, heuristic);
  LOG_DEBUG("AStar: bwd");
  seedBackward(backwardQueue, heuristic);

  // Initialize costs for seeded nodes
  if (sourceNodeIdx.has_value()) {
    LOG_DEBUG("AStar:  SRC fwdCost src:" << *sourceNodeIdx << "= 0");
    forwardCost[*sourceNodeIdx] = 0;
  } else if (sourceEdgeIdx.has_value()) {
    const auto &[srcFrom, srcTo] = edgeFromTos[*sourceEdgeIdx];
    LOG_DEBUG("AStar:  SRCfrom fwdCost (" << srcFrom << "->" << srcTo
                                          << ")= 0");
    forwardCost[srcFrom] = 0;
    if (srcTo != -1)
      forwardCost[srcTo] = 0;
  }

  if (targetNodeIdx.has_value()) {
    LOG_DEBUG("AStar:  TGT bwdCost tgt:" << *targetNodeIdx << "= 0");
    backwardCost[*targetNodeIdx] = 0;
  } else if (targetEdgeIdx.has_value()) {
    const auto &[tgtFrom, tgtTo] = edgeFromTos[*targetEdgeIdx];
    LOG_DEBUG("AStar:  TGTbwdCost (" << tgtFrom << "->" << tgtTo << ")= 0");
    backwardCost[tgtFrom] = 0;
    if (tgtTo != -1)
      backwardCost[tgtTo] = 0;
  }

  int meetingNode = -1;
  int bestCost = INT_MAX;

  // Main search loop
  while (!forwardQueue.empty() && !backwardQueue.empty()) {
    // Expand forward search
    if (!forwardQueue.empty()) {
      SearchState current = forwardQueue.top();
      forwardQueue.pop();

      // Check if we found a better path to this node
      if (current.cost > forwardCost[current.node])
        continue;

      // Check if this node exists in backward search
      if (backwardCost[current.node] < INT_MAX) {
        int totalCost = current.cost + backwardCost[current.node];
        if (totalCost < bestCost) {
          bestCost = totalCost;
          meetingNode = current.node;
        }
      }

      // Expand neighbors
      for (const auto &[neighbor, edgeIdx] : forwardConnections[current.node]) {
        // Check if edge and node are allowed
        if (!allowedEdges.empty() && !allowedEdges.count(edgeIdx))
          continue;
        if (!allowedNodes.empty() && !allowedNodes.count(neighbor))
          continue;

        // Per-agent perturbation: mix costBias with edgeIdx to get a small
        // (0-15) offset that varies per edge. costBias==0 → perEdge==0 (no change).
        int perEdge = (costBias == 0) ? 0
            : static_cast<int>(((static_cast<unsigned>(costBias) ^ static_cast<unsigned>(edgeIdx)) * 2654435761u) % static_cast<unsigned>(maxPerturbation + 1));
        int newCost = current.cost + edgeCosts[edgeIdx] + perEdge;
        if (newCost < forwardCost[neighbor]) {
          forwardCost[neighbor] = newCost;
          forwardParent[neighbor] = current.node;
          forwardParentEdge[neighbor] = edgeIdx;
          int h = heuristic(neighbor, true);
          forwardQueue.push({neighbor, edgeIdx, newCost, h});
        }
      }
    }

    // Expand backward search
    if (!backwardQueue.empty()) {
      LOG_DEBUG("AStar: bwd NOT empty: " << backwardQueue.size());
      SearchState current = backwardQueue.top();
      backwardQueue.pop();

      if (current.cost > backwardCost[current.node])
        continue;

      // Check if this node exists in forward search
      if (forwardCost[current.node] < INT_MAX) {
        int totalCost = current.cost + forwardCost[current.node];
        if (totalCost < bestCost) {
          bestCost = totalCost;
          meetingNode = current.node;
        }
      }

      // Expand neighbors in reverse direction
      for (const auto &[neighbor, edgeIdx] : reverseConnections[current.node]) {
        if (!allowedEdges.empty() && !allowedEdges.count(edgeIdx))
          continue;
        if (!allowedNodes.empty() && !allowedNodes.count(neighbor))
          continue;

        int perEdge = (costBias == 0) ? 0
            : static_cast<int>(((static_cast<unsigned>(costBias) ^ static_cast<unsigned>(edgeIdx)) * 2654435761u) % static_cast<unsigned>(maxPerturbation + 1));
        int newCost = current.cost + edgeCosts[edgeIdx] + perEdge;
        if (newCost < backwardCost[neighbor]) {
          backwardCost[neighbor] = newCost;
          backwardParent[neighbor] = current.node;
          backwardParentEdge[neighbor] = edgeIdx;
          int h = heuristic(neighbor, false);
          backwardQueue.push({neighbor, edgeIdx, newCost, h});
        }
      }
    }

    // Early termination if we found a path and both queues have higher costs
    if (meetingNode != -1) {
      LOG_DEBUG("AStar: => meetingNode: " << meetingNode);
      auto forwardTop = forwardQueue.empty() ? SearchState{-1, -1, INT_MAX, 0}
                                             : forwardQueue.top();
      auto backwardTop = backwardQueue.empty() ? SearchState{-1, -1, INT_MAX, 0}
                                               : backwardQueue.top();

      if (forwardTop.cost + forwardTop.heuristic >= bestCost &&
          backwardTop.cost + backwardTop.heuristic >= bestCost) {
        break;
      }
    }
  }

  // Reconstruct path if found
  if (meetingNode == -1)
    return {};

  // Reconstruct forward path (source to meeting node)
  LOG_DEBUG("AStar: RECONSTRUCT FWD from meeting: " << meetingNode);
  std::vector<int> forwardPath;
  int node = meetingNode;
  while (forwardParent[node] != -1) {
    forwardPath.push_back(forwardParentEdge[node]);
    node = forwardParent[node];
  }
  std::reverse(forwardPath.begin(), forwardPath.end());
  LOG_DEBUG("AStar: => fwdSize: " << forwardPath.size());

  // Reconstruct backward path (meeting node to target)
  LOG_DEBUG("AStar: RECONSTRUCT BWD from meeting: " << meetingNode);
  std::vector<int> backwardPath;
  node = meetingNode;
  while (backwardParent[node] != -1) {
    backwardPath.push_back(backwardParentEdge[node]);
    node = backwardParent[node];
  }
  LOG_DEBUG("AStar: => bwdSize: " << forwardPath.size());

  // Combine paths
  forwardPath.insert(forwardPath.end(), backwardPath.begin(),
                     backwardPath.end());
  return forwardPath;
}

std::vector<int>
SparseNavGraph::convertEdgesToNodePath(const std::vector<int> &edgePath,
                                       std::optional<int> sourceEdgeIdx,
                                       std::optional<int> sourceNodeIdx) const {
  std::vector<int> nodePath;
  if (edgePath.empty())
    return nodePath;

  if (sourceNodeIdx.has_value()) {
    nodePath.push_back(*sourceNodeIdx);
  } else if (sourceEdgeIdx.has_value()) {
    int firstEdge = edgePath[0];
    int srcFrom = edgeFromTos[*sourceEdgeIdx].first;
    int srcTo = edgeFromTos[*sourceEdgeIdx].second;

    bool isForward;
    if (edgeFromTos[firstEdge].first == srcFrom ||
        edgeFromTos[firstEdge].first == srcTo) {
      isForward = true;
    } else if (edgeFromTos[firstEdge].second == srcFrom ||
               edgeFromTos[firstEdge].second == srcTo) {
      isForward = false;
    } else {
      LOG_ERROR("ERROR edge doesn't connect to source");
      return {};
    }

    if (isForward) {
      nodePath.push_back(edgeFromTos[firstEdge].first);
      nodePath.push_back(edgeFromTos[firstEdge].second);
    } else {
      nodePath.push_back(edgeFromTos[firstEdge].second);
      nodePath.push_back(edgeFromTos[firstEdge].first);
    }
  } else {
    LOG_ERROR("Must provide either sourceEdgeIdx or sourceNodeIdx");
    return {};
  }

  for (int i = (sourceNodeIdx ? 0 : 1); i < edgePath.size(); ++i) {
    auto currentEdge = edgePath[i];
    int prevNode = nodePath.back();

    if (edgeFromTos[currentEdge].first == prevNode) {
      nodePath.push_back(edgeFromTos[currentEdge].second);
    } else if (edgeFromTos[currentEdge].second == prevNode) {
      nodePath.push_back(edgeFromTos[currentEdge].first);
    } else {
      LOG_ERROR("ERROR Non-contiguous edge path");
      break;
    }
  }

  return nodePath;
}

std::vector<int> SparseNavGraph::findZoneNodeToNodePath(
    Router::RouteCtx *ctx, const std::vector<int> &zoneBases,
    const std::vector<int> &zoneEdges, int sourceNodeIdx,
    int targetNodeIdx, int costBias, int maxPerturbation) const {
  if (ctx->lastRouteType == Router::RouteCtx::RouteType::NodeToNode &&
      ctx->routeSrcNodeIdx == sourceNodeIdx &&
      ctx->routeTgtNodeIdx == targetNodeIdx) {
    return ctx->routeNodes;
  }

  ctx->routeSrcNodeIdx = sourceNodeIdx;
  ctx->routeTgtNodeIdx = targetNodeIdx;
  ctx->lastRouteType = Router::RouteCtx::RouteType::NodeToNode;

  std::unordered_set<int> allowedEdges(zoneEdges.begin(), zoneEdges.end());
  std::unordered_set<int> allowedNodes(zoneBases.begin(), zoneBases.end());

  auto edgePath =
      bidirectionalAStarFlexible(sourceNodeIdx, std::nullopt, targetNodeIdx,
                                 std::nullopt, allowedEdges, allowedNodes, costBias, maxPerturbation);

  if (edgePath.empty()) {
    ctx->routeNodes = (sourceNodeIdx == targetNodeIdx)
                          ? std::vector<int>{sourceNodeIdx}
                          : std::vector<int>{};
    return ctx->routeNodes;
  }

  ctx->routeNodes =
      convertEdgesToNodePath(edgePath, std::nullopt, sourceNodeIdx);
  return ctx->routeNodes;
}

std::vector<int> SparseNavGraph::findZoneEdgeToNodePath(
    Router::RouteCtx *ctx, const std::vector<int> &zoneBases,
    const std::vector<int> &zoneEdges, int sourceEdgeIdx,
    int targetNodeIdx, int costBias, int maxPerturbation) const {
  LOG_DEBUG("FZe2np: bases: "
            << zoneBases.size() << " edges: " << zoneEdges.size()
            << " srcEdge: " << sourceEdgeIdx << " tgtNode: " << targetNodeIdx);
  if (ctx->lastRouteType == Router::RouteCtx::RouteType::EdgeToNode &&
      ctx->routeSrcEdgeIdx == sourceEdgeIdx &&
      ctx->routeTgtNodeIdx2 == targetNodeIdx) {
    LOG_DEBUG("FZe2np: => SAME ROUTE");
    return ctx->routeNodes;
  }

  ctx->routeSrcEdgeIdx = sourceEdgeIdx;
  ctx->routeTgtNodeIdx2 = targetNodeIdx;
  ctx->lastRouteType = Router::RouteCtx::RouteType::EdgeToNode;

  std::unordered_set<int> allowedEdges(zoneEdges.begin(), zoneEdges.end());
  std::unordered_set<int> allowedNodes(zoneBases.begin(), zoneBases.end());

  auto edgePath =
      bidirectionalAStarFlexible(std::nullopt, sourceEdgeIdx, targetNodeIdx,
                                 std::nullopt, allowedEdges, allowedNodes, costBias, maxPerturbation);
  LOG_DEBUG("FZe2np: AStar conv edges#: " << edgePath.size()
                                          << " to routeNodes");

  if (edgePath.empty()) {
    // A* met at the target with nothing to walk: the target is an end of the
    // source edge, so the route is just that end — follow the source edge to
    // it. This used to answer {otherEnd, target}, which sent the agent to the
    // FAR end first and back along the same edge (CuteLott
    // specs/features/distance_map_graph.md §6c, DMG-08).
    const auto &[srcFrom, srcTo] = edgeFromTos[sourceEdgeIdx];
    if (srcTo == targetNodeIdx || srcFrom == targetNodeIdx)
      ctx->routeNodes = {targetNodeIdx};
    else
      ctx->routeNodes = {};
    return ctx->routeNodes;
  }

  ctx->routeNodes =
      convertEdgesToNodePath(edgePath, sourceEdgeIdx, std::nullopt);
  return ctx->routeNodes;
}

std::vector<int> SparseNavGraph::findRouteWithAllowedSets(
    Router::RouteCtx *ctx, const std::vector<int> &allowedNodes,
    const std::vector<int> &allowedEdges, std::optional<int> sourceNodeIdx,
    std::optional<int> sourceEdgeIdx, int targetNodeIdx, int costBias,
    int maxPerturbation) const {
  std::unordered_set<int> allowedNodesSet(allowedNodes.begin(),
                                          allowedNodes.end());
  std::unordered_set<int> allowedEdgesSet(allowedEdges.begin(),
                                          allowedEdges.end());

  auto edgePath = bidirectionalAStarFlexible(sourceNodeIdx, sourceEdgeIdx,
                                             targetNodeIdx, std::nullopt,
                                             allowedEdgesSet, allowedNodesSet,
                                             costBias, maxPerturbation);

  if (sourceNodeIdx.has_value()) {
    return convertEdgesToNodePath(edgePath, std::nullopt, *sourceNodeIdx);
  } else if (sourceEdgeIdx.has_value()) {
    return convertEdgesToNodePath(edgePath, *sourceEdgeIdx, std::nullopt);
  } else {
    LOG_ERROR("findRouteWithAllowedSets: no source provided (neither node nor edge)");
    return {};
  }
}

std::vector<int>
SparseNavGraph::findZonePathBFS(const std::vector<GridType::ZoneInfo> &zones,
                                int sourceZoneId, int targetZoneId) {
  if (sourceZoneId == targetZoneId)
    return {sourceZoneId};

  std::queue<int> q;
  std::unordered_map<int, int> parent;
  std::unordered_set<int> visited;

  q.push(sourceZoneId);
  parent[sourceZoneId] = -1;
  visited.insert(sourceZoneId);

  while (!q.empty()) {
    int current = q.front();
    q.pop();

    if (current == targetZoneId) {
      // Reconstruct path
      std::vector<int> path;
      for (int zone = targetZoneId; zone != -1; zone = parent[zone]) {
        path.push_back(zone);
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    for (int neighbor : zones[current].adjacentZones) {
      if (visited.find(neighbor) == visited.end()) {
        visited.insert(neighbor);
        parent[neighbor] = current;
        q.push(neighbor);
      }
    }
  }

  return {}; // No path found
}

int SparseNavGraph::findClosestNodeToBoundary(
    const GridType::Point &boundarySink,
    const std::vector<int> &candidateNodes) const {
  int best = -1;
  int bestDist = std::numeric_limits<int>::max();
  for (int n : candidateNodes) {
    int d = std::abs(nodePoints[n].first  - boundarySink.first)
          + std::abs(nodePoints[n].second - boundarySink.second);
    if (d < bestDist) {
      bestDist = d;
      best = n;
    }
  }
  return best;
}

std::vector<int> SparseNavGraph::findDistantRouteViaBoundaries(
    Router::RouteCtx *ctx,
    const std::vector<GridType::ZoneInfo> &zones,
    const std::vector<int> &zonePath,
    std::optional<int> sourceNodeIdx,
    std::optional<int> sourceEdgeIdx,
    int targetNodeIdx,
    int costBias, int maxPerturbation) const {

  // Build waypoint nodes: for each zone-to-zone transition in zonePath, pick a
  // boundary crossing point and find the nearest base node to it.
  std::vector<int> waypoints;
  for (int i = 0; i + 1 < static_cast<int>(zonePath.size()) - 1; ++i) {
    int zFrom = zonePath[i];
    int zTo   = zonePath[i + 1];
    const auto &bcMap = zones[zFrom].zoneBoundaryCellMap;
    auto it = bcMap.find(zTo);
    // Flatten across all base-edge slots (BoundaryCellMap is now
    // unordered_map<int, vector<BoundaryCells>> — one slot per crossing).
    std::vector<const GridType::BoundaryInfo *> flat;
    if (it != bcMap.end()) {
      for (const auto &slot : it->second) {
        for (const auto &bi : slot) {
          flat.push_back(&bi);
        }
      }
    }
    if (flat.empty()) {
      LOG_INFO("FR: BdyWpt: no boundary cells from zone " << zFrom
               << " to " << zTo << "; aborting");
      return {};
    }
    // Pick a crossing cell biased by costBias so different agents use different
    // boundary points.  The bias mixes in the transition index for additional variety.
    int pick = static_cast<int>((static_cast<unsigned>(costBias + i) * 2654435761u) >> 26)
               % static_cast<int>(flat.size());
    const GridType::BoundaryInfo *picked = flat[pick];
    int waypointNode = findClosestNodeToBoundary(picked->sink,
                                                 zones[zFrom].baseNodeIdxs);
    if (waypointNode < 0) {
      LOG_INFO("FR: BdyWpt: no node near boundary at "
               << picked->sink.first << "," << picked->sink.second
               << "; aborting");
      return {};
    }
    waypoints.push_back(waypointNode);
  }
  waypoints.push_back(targetNodeIdx);

  // Chain small A* calls: one per zone pair, restricted to those two zones.
  std::vector<int> fullRoute;
  std::optional<int> curNode = sourceNodeIdx;
  std::optional<int> curEdge = sourceEdgeIdx;
  for (int i = 0; i < static_cast<int>(waypoints.size()); ++i) {
    int zFrom = zonePath[i];
    int zTo   = zonePath[std::min(i + 1, static_cast<int>(zonePath.size()) - 1)];
    const auto &zoneA = zones[zFrom];
    const auto &zoneB = zones[zTo];

    std::vector<int> allowedNodes = zoneA.baseNodeIdxs;
    allowedNodes.insert(allowedNodes.end(),
                        zoneB.baseNodeIdxs.begin(), zoneB.baseNodeIdxs.end());
    std::vector<int> allowedEdges = zoneA.baseEdgeIdxs;
    allowedEdges.insert(allowedEdges.end(),
                        zoneB.baseEdgeIdxs.begin(), zoneB.baseEdgeIdxs.end());

    int wp = waypoints[i];
    auto segment = findRouteWithAllowedSets(ctx, allowedNodes, allowedEdges,
                                            curNode, curEdge, wp, costBias, maxPerturbation);
    if (segment.empty()) {
      LOG_INFO("FR: BdyWpt: segment " << i << " (zone " << zFrom << "->"
               << zTo << " wp=" << wp << ") failed; aborting");
      return {};
    }

    if (fullRoute.empty()) {
      fullRoute = segment;
    } else {
      // segment[0] is the junction node shared with the previous segment's tail
      fullRoute.insert(fullRoute.end(), segment.begin() + 1, segment.end());
    }
    // Next segment starts from the waypoint node
    curNode = wp;
    curEdge = std::nullopt;
  }

  LOG_INFO("FR: BdyWpt: route via " << waypoints.size() << " waypoints, "
           << fullRoute.size() << " nodes");
  return fullRoute;
}

std::vector<int> SparseNavGraph::findRoute(
    Router::RouteCtx *ctx, const std::vector<GridType::ZoneInfo> &zones,
    const std::vector<GridType::AbstractEdge> &abstractEdges,
    std::optional<int> sourceNodeIdx, std::optional<int> sourceEdgeIdx,
    int targetNodeIdx, int sourceZoneId, int targetZoneId,
    int zoneRelationship, int costBias, int maxPerturbation) const {
  // Case 1: Same zone
  if (zoneRelationship == -1) {
    LOG_DEBUG("FR: Same srcZone: " << sourceZoneId);
    const auto &zone = zones[sourceZoneId];

    std::vector<int> r;
    if (sourceNodeIdx.has_value()) {
      LOG_DEBUG("FR:   Find NodeToPath");
      r = findZoneNodeToNodePath(ctx, zone.baseNodeIdxs, zone.baseEdgeIdxs,
                                 *sourceNodeIdx, targetNodeIdx, costBias, maxPerturbation);
    } else if (sourceEdgeIdx.has_value()) {
      LOG_DEBUG("FR:   Find EdgeToPath");
      r = findZoneEdgeToNodePath(ctx, zone.baseNodeIdxs, zone.baseEdgeIdxs,
                                 *sourceEdgeIdx, targetNodeIdx, costBias, maxPerturbation);
    } else {
      LOG_INFO("FR: Same zone but no source node or edge — unresolvable source");
      return {};
    }
    if (!r.empty())
      return r;
    LOG_INFO("FR: Same-zone routing failed; falling back to full-graph A*");
  }
  // Case 2: Adjacent zones
  else if (zoneRelationship >= 0) {
    LOG_DEBUG("FR: Adjacent srcZ: " << sourceZoneId
                                    << " tgtZ:: " << targetZoneId);
    const auto &sourceZone = zones[sourceZoneId];
    const auto &targetZone = zones[targetZoneId];

    // Combine both zones
    std::vector<int> allowedNodes = sourceZone.baseNodeIdxs;
    allowedNodes.insert(allowedNodes.end(), targetZone.baseNodeIdxs.begin(),
                        targetZone.baseNodeIdxs.end());

    std::vector<int> allowedEdges = sourceZone.baseEdgeIdxs;
    allowedEdges.insert(allowedEdges.end(), targetZone.baseEdgeIdxs.begin(),
                        targetZone.baseEdgeIdxs.end());

    LOG_DEBUG("FR:   FindWithAllSets. nodes:"
              << allowedNodes.size() << " edges: " << allowedEdges.size());
    auto r = findRouteWithAllowedSets(ctx, allowedNodes, allowedEdges,
                                      sourceNodeIdx, sourceEdgeIdx,
                                      targetNodeIdx, costBias, maxPerturbation);
    if (!r.empty())
      return r;
    LOG_INFO("FR: Adjacent-zone routing failed; falling back to full-graph A*");
  }
  // Case 3: Distant zones
  else {
    LOG_DEBUG("FR: Distant: " << sourceZoneId << " tgtZ:: " << targetZoneId);
    std::vector<int> zonePath =
        findZonePathBFS(zones, sourceZoneId, targetZoneId);

    if (!zonePath.empty()) {
      // Try boundary-waypoint routing first: small per-zone-pair A* calls.
      auto r = findDistantRouteViaBoundaries(ctx, zones, zonePath,
                                             sourceNodeIdx, sourceEdgeIdx,
                                             targetNodeIdx, costBias, maxPerturbation);
      if (!r.empty())
        return r;
      LOG_INFO("FR: Boundary-waypoint routing failed; trying combined-zone A*");

      // Combine all zones along the path
      std::vector<int> allowedNodes, allowedEdges;
      LOG_DEBUG("FR: Make sets for " << zonePath.size() << " zones");
      for (int zoneId : zonePath) {
        const auto &zone = zones[zoneId];
        LOG_DEBUG("  Add zone: " << zoneId << " nodes: "
                                 << zone.baseNodeIdxs.size() << " edges: "
                                 << zone.baseEdgeIdxs.size());
        LOG_DEBUG_CONT("      nodes: ");
        LOG_DEBUG_FOR(auto z : zone.baseNodeIdxs, z << " ");
        LOG_DEBUG_CONT("      edges: ");
        LOG_DEBUG_FOR(auto e : zone.baseEdgeIdxs, e << " ");
        LOG_DEBUG("");
        allowedNodes.insert(allowedNodes.end(), zone.baseNodeIdxs.begin(),
                            zone.baseNodeIdxs.end());
        allowedEdges.insert(allowedEdges.end(), zone.baseEdgeIdxs.begin(),
                            zone.baseEdgeIdxs.end());
      }
      LOG_DEBUG("FR:   Made sets. nodes:" << allowedNodes.size()
                                          << " edges: " << allowedEdges.size());
      auto r2 = findRouteWithAllowedSets(ctx, allowedNodes, allowedEdges,
                                         sourceNodeIdx, sourceEdgeIdx,
                                         targetNodeIdx, costBias, maxPerturbation);
      if (!r2.empty())
        return r2;
      LOG_INFO("FR: Combined-zone A* failed; falling back to full-graph A*");
    } else {
      LOG_INFO("FR: Zone BFS found no path; falling back to full-graph A*");
    }
  }

  // Full-graph fallback: zone-restricted routing exhausted all options without
  // finding a path. This happens when the source node sits at a zone boundary
  // and its connections cross into zones not included in the restricted set.
  // Empty allowed sets = no restriction: the entire navigation graph is searched.
  LOG_INFO("FR: Full-graph A* src=" << (sourceNodeIdx ? *sourceNodeIdx : -1)
                                    << " srcE="
                                    << (sourceEdgeIdx ? *sourceEdgeIdx : -1)
                                    << " tgt=" << targetNodeIdx);
  auto edgePath =
      bidirectionalAStarFlexible(sourceNodeIdx, sourceEdgeIdx, targetNodeIdx,
                                 std::nullopt, {}, {}, costBias, maxPerturbation);
  if (sourceNodeIdx.has_value())
    return convertEdgesToNodePath(edgePath, std::nullopt, *sourceNodeIdx);
  if (sourceEdgeIdx.has_value())
    return convertEdgesToNodePath(edgePath, *sourceEdgeIdx, std::nullopt);
  return {};
}

///////////////////////////////////////////////////////////////////////////////////////////

MathStuff::Grid2D<uint32_t>
makeEdgeGrid(const std::vector<GridType::Edge> edges,
             const GridType::Grid &grid) {
  const int rows = grid.size();
  const int cols = grid[0].size();
  MathStuff::Grid2D<uint32_t> result(cols, rows, -1);
  MathStuff::Grid2D<int> distsFromEdge(cols, rows, -1);

  // Multi-source BFS setup
  std::queue<std::tuple<GridType::Point, uint32_t, int>> q;
  for (int idx = 0; idx < edges.size(); ++idx) {
    const auto &edge = edges.at(idx);

    int half = 0;
    int halfCount = edge.path.size() / 2;
    for (int dist = 0; dist < edge.path.size(); ++dist) {
      const auto p = edge.path.at(dist);
      uint32_t val = (dist << 16) | half | idx;
      result.put(p.first, p.second, val);
      if (halfCount && --halfCount == 0)
        half = GridType::EDGE_HALF;
      q.emplace(p, val, 0);
      distsFromEdge.put(p.first, p.second, 0);
    }
  }

  // BFS propagation
  while (!q.empty()) {
    auto [pos, v, d] = q.front();
    q.pop();

    ++d;
    int dist = v >> 16;
    for (const auto &dir : GridType::directions8) {
      GridType::Point next = {pos.first + dir.first, pos.second + dir.second};
      if (grid[next.second][next.first] &
          (GridType::WALL | GridType::NODE | GridType::EDGE))
        continue;

      int cell = result.get(next.first, next.second);
      if (cell == -1) {
        result.put(next.first, next.second, v);
        q.emplace(next, v, d);
        distsFromEdge.put(next.first, next.second, d);
      } else {
        int curDist = distsFromEdge.get(next.first, next.second);
        if (d < curDist) {
          result.put(next.first, next.second, v);
          q.emplace(next, v, d);
          distsFromEdge.put(next.first, next.second, d);
        }
      }
    }
  }
  return result;
}

int computeMedianEdgeCost(const std::vector<int>& edgeCosts) {
  std::vector<int> costs;
  costs.reserve(edgeCosts.size());
  for (int c : edgeCosts) {
    if (c != 0xffff) costs.push_back(c);
  }
  if (costs.empty()) return 0;
  auto mid = costs.begin() + static_cast<ptrdiff_t>(costs.size() / 2);
  std::nth_element(costs.begin(), mid, costs.end());
  return *mid;
}

SparseNavGraph buildSparseGraph(const std::vector<GridType::Point> &baseNodes,
                                const std::vector<GridType::Point> &deadEnds,
                                const std::vector<GridType::Edge> &baseEdges,
                                const GridType::Grid &infoGrid) {
  SparseNavGraph g;
  const int numNodes = baseNodes.size();

  // Initialize adjacency lists
  g.forwardConnections.resize(numNodes);
  g.reverseConnections.resize(numNodes);
  g.nodeToEdgeIdxs.resize(numNodes);
  g.edgeCosts.reserve(baseEdges.size());
  g.edgeFromTos.reserve(baseEdges.size());
  g.nodePoints = baseNodes;

  for (size_t i = 0; i < baseEdges.size(); ++i) {
    const GridType::Edge &e = baseEdges[i];
    g.edgeCosts.push_back(e.toDeadEnd ? 0xffff : e.path.size());
    g.edgeFromTos.emplace_back(e.from, e.toDeadEnd ? -1 : e.to);

    if (e.toDeadEnd) {
      // Dead-end edges lead to cul-de-sacs and must NOT enter the A* routing
      // graph. e.to is a dead-end index — a different namespace from base-node
      // indices — so inserting it into forwardConnections/reverseConnections
      // would corrupt the graph with spurious cross-namespace edges. Dead-end
      // access is handled separately via tgtDeadEndEdgeIdx in Phase D/F.
      g.deadendConnection[e.to] = {e.from, i};
    } else {
      g.forwardConnections[e.from].emplace_back(e.to, i);
      g.reverseConnections[e.from].emplace_back(e.to, i);
      g.reverseConnections[e.to].emplace_back(e.from, i);
      g.forwardConnections[e.to].emplace_back(e.from, i);
      g.nodeToEdgeIdxs[e.from].push_back(i);
      g.nodeToEdgeIdxs[e.to].push_back(i);
    }
  }
  // DMG-21 (CuteLott distance_map_graph.md): a dead end no edge reaches cannot
  // be routed to, so say so (DMG-20 was such a loss, found only by its symptom).
  for (int d = 0; d < static_cast<int>(deadEnds.size()); ++d) {
    if (g.deadendConnection.count(d) == 0) {
      LOG_ERROR("SNG: dead end " << d << " at " << deadEnds[d].first << ","
                                 << deadEnds[d].second << " has no edge");
    }
  }

  g.edgeGrid = makeEdgeGrid(baseEdges, infoGrid);

  g.medianEdgeCost = computeMedianEdgeCost(g.edgeCosts);
  
  return g;
}

void buildAbstractConnectivity(
    SparseNavGraph &graph,
    const std::vector<GridToGraph::AbstractLevel> &abstractLevels,
    const GridType::Grid &infoGrid,
    const std::vector<GridType::Point> &baseNodes) {

  if (abstractLevels.empty())
    return;

  graph.abstractForwardConnections.resize(abstractLevels.size());
  graph.abstractFlowGrids.resize(abstractLevels.size());

  int rows = infoGrid.size();
  int cols = infoGrid[0].size();

  for (size_t lvl = 0; lvl < abstractLevels.size(); ++lvl) {
    const auto &level = abstractLevels[lvl];
    int numNodes = level.abstractNodes.size();

    // 1. Build Adjacency List
    auto &fwdConns = graph.abstractForwardConnections[lvl];
    fwdConns.resize(numNodes);
    for (size_t eIdx = 0; eIdx < level.abstractEdges.size(); ++eIdx) {
      const auto &edge = level.abstractEdges[eIdx];
      fwdConns[edge.from].push_back({edge.to, (int)eIdx});
      fwdConns[edge.to].push_back({edge.from, (int)eIdx}); // Bidirectional
    }

    // 2. Build Flow Grid for nearest Abstract Node
    auto &flowGrid = graph.abstractFlowGrids[lvl];
    flowGrid = MathStuff::Grid2D<uint8_t>(cols, rows, 255); // NO_DIR
    MathStuff::Grid2D<uint16_t> distGrid(cols, rows, 65535);

    using QueueItem = std::pair<uint16_t, GridType::Point>;
    auto cmp = [](const QueueItem &a, const QueueItem &b) {
      return a.first > b.first;
    };
    std::priority_queue<QueueItem, std::vector<QueueItem>, decltype(cmp)> queue(
        cmp);

    for (const auto &abNode : level.abstractNodes) {
      if (abNode.baseCenterNode != -1) {
        const auto &center = baseNodes[abNode.baseCenterNode];
        int x = center.first;
        int y = center.second;
        flowGrid.put(x, y, 254); // SINK
        distGrid.put(x, y, 0);
        queue.push({0, {x, y}});
      }
    }

    while (!queue.empty()) {
      auto [currentDist, current] = queue.top();
      queue.pop();

      int x = current.first;
      int y = current.second;

      if (currentDist > distGrid.get(x, y))
        continue;

      for (int dirIdx = 0; dirIdx < 8; ++dirIdx) {
        const auto &dir = GridType::directions8[dirIdx];
        int nx = x + dir.first;
        int ny = y + dir.second;

        if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
          continue;

        int neighborCell = infoGrid[ny][nx];
        if (neighborCell & GridType::WALL)
          continue;

        uint16_t moveCost = (dirIdx % 2 == 0) ? 10 : 14;
        uint16_t newDist = currentDist + moveCost;

        if (newDist < distGrid.get(nx, ny)) {
          distGrid.put(nx, ny, newDist);
          flowGrid.put(nx, ny, GridType::reverseDirIndex[dirIdx]);
          queue.push({newDist, {nx, ny}});
        }
      }
    }
  }
}

} // namespace Routing
} // namespace DistanceMap
