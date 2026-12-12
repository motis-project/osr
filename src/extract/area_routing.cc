#include "osr/extract/area_routing.h"

#include <cmath>
#include <algorithm>
#include <limits>
#include <numbers>
#include <optional>
#include <queue>
#include <tuple>

#include "geo/constants.h"
#include "geo/webmercator.h"

#include "utl/insert_sorted.h"

#include "osr/extract/point_in_polygon.h"
#include "osr/types.h"

namespace osr {

namespace {

constexpr auto kInvalid = std::numeric_limits<std::uint32_t>::max();

// Coordinates relative to the first vertex of the area. Below kMaxAreaExtent,
// all cross products fit into 2^50 and can be summed up over a ring.
using vec = geo::xy<std::int64_t>;

constexpr int sign(std::int64_t const x) {
  return x > 0 ? 1 : (x < 0 ? -1 : 0);
}

// Search key of one side of a line vertex (see types.h).
constexpr std::uint64_t make_line_side_key(std::size_t const corner) {
  return kAreaLineSideKeyBits | corner;
}

// Fixed-point coordinates are 1e-7 degrees.
constexpr auto kMetersPerUnit = geo::kApproxDistanceLatDegrees * 1e-7;

// Search graph edge lengths are stored as float: a path within the allowed
// stretch may come out slightly longer.
constexpr auto kRelativeLengthTolerance = 1e-5;
constexpr auto kAbsoluteLengthTolerance = 1e-3;  // meters

// A corner of a ring, stored so that the walkable side is on the left when
// walking prev -> corner -> next (outer ring counter-clockwise, holes
// clockwise).
struct corner {
  vec pos_;
  std::uint32_t prev_, next_;
  std::uint32_t node_;  // search graph node, shared by corners with equal id
  area_routing_result::vertex_ref ref_;
  bool entry_;
  bool reflex_;
  // Free-standing point inside the area: no outline (prev_ == next_ ==
  // itself), stored after all outline corners.
  bool free_;
  // End of an open line (prev_ == next_): walkable in every direction except
  // along the line, paths bend around it.
  bool end_{false};
};

// Is the direction d, seen from corner c, pointing into the walkable side?
bool points_inside(std::vector<corner> const& corners,
                   corner const& c,
                   vec const d) {
  if (c.free_) {
    return true;
  }
  auto const a = corners[c.next_].pos_ - c.pos_;
  auto const b = corners[c.prev_].pos_ - c.pos_;
  if (c.end_) {
    return a.cross(d) != 0 || a.dot(d) < 0;
  }
  if (c.prev_ == c.next_ && a == vec{0, 0}) {
    return true;  // single vertex inside the area
  }
  auto const turn = a.cross(b);  // > 0: convex corner
  if (turn > 0) {
    return a.cross(d) > 0 && d.cross(b) > 0;
  } else if (turn < 0) {
    // Not within the (closed) blocked wedge between prev and next.
    return !(b.cross(d) >= 0 && d.cross(a) >= 0);
  } else {
    // Straight continuation. Spikes (a and b parallel) have no inside.
    return a.dot(b) < 0 && a.cross(d) > 0;
  }
}

// Does a line through the reflex corner c in direction d touch the corner
// without cutting it? Only then a shortest path can bend at c.
bool is_tangent(std::vector<corner> const& corners,
                corner const& c,
                vec const d) {
  auto const s1 = sign(d.cross(corners[c.next_].pos_ - c.pos_));
  auto const s2 = sign(d.cross(corners[c.prev_].pos_ - c.pos_));
  return s1 * s2 >= 0;
}

// Is the open segment p-q free of outline crossings and outline vertices?
// Only the first n_outline corners are part of the outline.
bool is_unobstructed(std::vector<corner> const& corners,
                     std::uint32_t const n_outline,
                     std::vector<int>& side,
                     vec const p,
                     vec const q) {
  auto const d = q - p;
  auto const len2 = d.dot(d);
  for (auto i = 0U; i != n_outline; ++i) {
    auto const& c = corners[i];
    auto const s = geo::orientation(p, q, c.pos_);
    side[i] = s;
    if (s == 0) {
      auto const t = (c.pos_ - p).dot(d);
      if (t > 0 && t < len2) {
        return false;  // outline vertex on the segment
      }
    }
  }
  for (auto i = 0U; i != n_outline; ++i) {
    auto const j = corners[i].next_;
    if (side[i] * side[j] < 0 &&
        geo::orientation(corners[i].pos_, corners[j].pos_, p) *
                geo::orientation(corners[i].pos_, corners[j].pos_, q) <
            0) {
      return false;  // proper crossing
    }
  }
  return true;
}

struct edge {
  std::uint32_t to_;
  float dist_;
  // Part of the routing graph already (outline, links): not generated.
  bool existing_;
};

struct search_graph {
  void add(std::uint32_t const a,
           std::uint32_t const b,
           float const dist,
           bool const existing) {
    out_[a].push_back({b, dist, existing});
    out_[b].push_back({a, dist, existing});
  }

  std::vector<std::vector<edge>> out_;
};

struct dijkstra {
  struct label {
    friend bool operator>(label const& a, label const& b) {
      return std::tie(a.dist_, a.node_) > std::tie(b.dist_, b.node_);
    }
    double dist_;
    std::uint32_t node_;
  };

  // All distances from start.
  void run(search_graph const& g, std::uint32_t const start) {
    if (dist_.size() != g.out_.size()) {
      dist_.assign(g.out_.size(), std::numeric_limits<double>::max());
      pred_.assign(g.out_.size(), kInvalid);
    } else {
      for (auto const n : touched_) {
        dist_[n] = std::numeric_limits<double>::max();
        pred_[n] = kInvalid;
      }
    }
    touched_.clear();
    pq_ = {};
    dist_[start] = 0.0;
    touched_.push_back(start);
    pq_.push({0.0, start});
    while (!pq_.empty()) {
      auto const [d, u] = pq_.top();
      pq_.pop();
      if (d > dist_[u]) {
        continue;
      }
      for (auto const& e : g.out_[u]) {
        auto const nd = d + static_cast<double>(e.dist_);
        if (nd < dist_[e.to_]) {
          touched_.push_back(e.to_);
          dist_[e.to_] = nd;
          pred_[e.to_] = u;
          pq_.push({nd, e.to_});
        }
      }
    }
  }

  std::vector<double> dist_;
  std::vector<std::uint32_t> pred_;
  std::vector<std::uint32_t> touched_;
  std::priority_queue<label, std::vector<label>, std::greater<>> pq_;
};

// The steps of compute_area_ways. Each step returns false if the area has to
// be skipped (result_.status_ says why).
struct area_router {
  struct ring_range {
    std::uint32_t base_, n_;
    bool routable_;  // part of the routing graph (see ring_routable_)
  };

  struct entry_pair {
    double dist_;
    std::uint32_t from_, to_;  // indices into entries_
  };

  area_router(area const& a, area_routing_options const& opt)
      : a_{a}, opt_{opt} {}

  area_routing_result run() {
    if (!add_rings() || !add_lines()) {
      return std::move(result_);
    }
    add_interior_points();
    mark_reflex_corners();
    make_nodes();
    if (!select_entries() || !select_candidates()) {
      return std::move(result_);
    }
    init_distance();
    build_search_graph();
    add_existing_connections();
    if (opt_.approach_ == area_routing_options::approach::kVisibilityGraph) {
      add_all_search_edges();
    } else {
      compute_shortest_paths();
      run_spanner();
    }
    extract_ways();
    return std::move(result_);
  }

  bool fail(area_routing_status const s) {
    result_.status_ = s;
    return false;
  }

  // Relative to the first vertex, nullopt if too far away.
  std::optional<vec> to_local(point const p) const {
    auto const pos = vec{std::int64_t{p.lat_} - origin_.lat_,
                         std::int64_t{p.lng_} - origin_.lng_};
    if (std::abs(pos.x_) >= kMaxAreaExtent ||
        std::abs(pos.y_) >= kMaxAreaExtent) {
      return std::nullopt;
    }
    return pos;
  }

  // Outer ring and holes, with the walkable side on the left.
  bool add_rings() {
    if (a_.rings_.empty() || a_.rings_.front().size() < 3U) {
      return fail(area_routing_status::kInvalid);
    }
    origin_ = a_.rings_.front().front().pos_;
    for (auto r = 0U; r != a_.rings_.size(); ++r) {
      auto const& ring = a_.rings_[r];
      auto const n = static_cast<std::uint32_t>(ring.size());
      auto const is_point = r != 0U && n == 1U && ring.front().entry_;
      if (n < 3U && !is_point) {
        if (r == 0U) {
          return fail(area_routing_status::kInvalid);
        }
        continue;
      }

      auto const base = static_cast<std::uint32_t>(corners_.size());
      auto doubled_area = std::int64_t{0};
      for (auto i = 0U; i != n; ++i) {
        auto const pos = to_local(ring[i].pos_);
        if (!pos.has_value()) {
          return fail(area_routing_status::kTooLarge);
        }
        corners_.push_back({.pos_ = *pos,
                            .prev_ = base + (i + n - 1U) % n,
                            .next_ = base + (i + 1U) % n,
                            .node_ = kInvalid,
                            .ref_ = {r, i},
                            .entry_ = ring[i].entry_,
                            .reflex_ = false,
                            .free_ = false});
        ids_.push_back(ring[i].id_);
      }
      for (auto i = base; i != base + n; ++i) {
        doubled_area +=
            corners_[i].pos_.cross(corners_[corners_[i].next_].pos_);
      }
      if (is_point) {
        // Its own neighbor: no outline segment, never reflex.
        ring_ranges_.push_back({base, n, false});
        continue;
      }
      if (doubled_area == 0) {
        if (r == 0U) {
          return fail(area_routing_status::kInvalid);
        }
        corners_.resize(base);
        ids_.resize(base);
        continue;
      }

      // Outer ring counter-clockwise, holes clockwise.
      if ((doubled_area > 0) != (r == 0U)) {
        for (auto i = base; i != base + n; ++i) {
          std::swap(corners_[i].prev_, corners_[i].next_);
        }
      }
      ring_ranges_.push_back({base, n, r < a_.n_routable_rings_});
    }
    return true;
  }

  // Lines (barriers), walkable on both sides: an open line becomes a ring
  // around it (there and back) whose ends are spikes, a closed line two
  // rings, one per side.
  bool add_lines() {
    auto const n_rings = static_cast<std::uint32_t>(a_.rings_.size());
    auto const same_pos = [](area::vertex const& x, area::vertex const& y) {
      return x.pos_.lat_ == y.pos_.lat_ && x.pos_.lng_ == y.pos_.lng_;
    };

    // An end of a line is only walked around if it is free: strictly inside
    // the area and not on another line. A fence that ends at the outline, at
    // a wall or at another fence leaves no gap.
    using line_position = std::tuple<std::int32_t, std::int32_t, std::uint32_t>;
    auto line_positions = std::vector<line_position>{};
    for (auto l = 0U; l != a_.lines_.size(); ++l) {
      for (auto const& v : a_.lines_[l]) {
        line_positions.emplace_back(v.pos_.lat_, v.pos_.lng_, l);
      }
    }
    std::ranges::sort(line_positions);
    auto const is_free_end = [&](area::vertex const& v, std::uint32_t const l) {
      auto const [lo, hi] = std::ranges::equal_range(
          line_positions, std::pair{v.pos_.lat_, v.pos_.lng_}, {},
          [](line_position const& x) {
            return std::pair{std::get<0>(x), std::get<1>(x)};
          });
      return std::all_of(
                 lo, hi,
                 [&](line_position const& x) { return std::get<2>(x) == l; }) &&
             locate_in_rings(a_.rings_, v.pos_, &area::vertex::pos_) ==
                 point_location::kInside;
    };

    auto seq = std::vector<std::uint32_t>{};
    for (auto l = 0U; l != a_.lines_.size(); ++l) {
      auto const& line = a_.lines_[l];
      seq.clear();
      for (auto i = 0U; i != line.size(); ++i) {
        if (seq.empty() || !same_pos(line[i], line[seq.back()])) {
          seq.push_back(i);
        }
      }
      auto const closed =
          seq.size() > 3U && same_pos(line[seq.front()], line[seq.back()]);
      if (closed) {
        seq.pop_back();
      }
      if (seq.size() < 2U) {
        continue;
      }

      auto const add_ring = [&](bool const is_open) {
        auto const base = static_cast<std::uint32_t>(corners_.size());
        auto const n = static_cast<std::uint32_t>(seq.size());
        auto const last_end = (n + 2U) / 2U - 1U;  // index of the far end
        for (auto k = 0U; k != n; ++k) {
          auto const& v = line[seq[k]];
          auto const pos = to_local(v.pos_);
          if (!pos.has_value()) {
            return false;
          }
          corners_.push_back({.pos_ = *pos,
                              .prev_ = base + (k + n - 1U) % n,
                              .next_ = base + (k + 1U) % n,
                              .node_ = kInvalid,
                              .ref_ = {n_rings + l, seq[k]},
                              .entry_ = v.entry_,
                              .reflex_ = false,
                              .free_ = false,
                              .end_ = is_open && (k == 0U || k == last_end) &&
                                      is_free_end(v, l)});
          // The two sides of a line vertex that is no entry must not share a
          // search node, else paths would cross the line there.
          ids_.push_back(v.entry_ && !v.blocked_
                             ? v.id_
                             : make_line_side_key(corners_.size() - 1U));
          line_ids_.push_back(v.id_);
        }
        ring_ranges_.push_back({base, n, false});
        return true;
      };
      if (closed) {
        auto ok = add_ring(false);
        std::ranges::reverse(seq);
        ok = ok && add_ring(false);
        if (!ok) {
          return fail(area_routing_status::kTooLarge);
        }
      } else {
        for (auto i = seq.size() - 1U; i-- > 1U;) {
          seq.push_back(seq[i]);
        }
        if (!add_ring(true)) {
          return fail(area_routing_status::kTooLarge);
        }
      }
    }
    return true;
  }

  // Entries that are not on the outline: point corners behind the outline
  // corners. They have to be strictly inside (exact test), otherwise a line
  // of sight could run along or outside of the outline.
  void add_interior_points() {
    n_outline_ = static_cast<std::uint32_t>(corners_.size());
    if (a_.interior_.empty()) {
      return;
    }
    auto outline_ids = ids_;
    outline_ids.insert(end(outline_ids), begin(line_ids_), end(line_ids_));
    std::ranges::sort(outline_ids);
    for (auto i = 0U; i != a_.interior_.size(); ++i) {
      auto const& v = a_.interior_[i];
      auto const pos = to_local(v.pos_);
      if (!pos.has_value() || std::ranges::binary_search(outline_ids, v.id_) ||
          locate_in_rings(a_.rings_, v.pos_, &area::vertex::pos_) !=
              point_location::kInside) {
        continue;
      }
      auto const self = static_cast<std::uint32_t>(corners_.size());
      corners_.push_back(
          {.pos_ = *pos,
           .prev_ = self,
           .next_ = self,
           .node_ = kInvalid,
           .ref_ = {area_routing_result::vertex_ref::kInterior, i},
           .entry_ = true,
           .reflex_ = false,
           .free_ = true});
      ids_.push_back(v.id_);
    }
  }

  void mark_reflex_corners() {
    for (auto& c : corners_) {
      c.reflex_ = c.end_ || (c.pos_ - corners_[c.prev_].pos_)
                                    .cross(corners_[c.next_].pos_ - c.pos_) < 0;
    }
  }

  // Search graph nodes: one per distinct vertex id.
  void make_nodes() {
    auto order = std::vector<std::uint32_t>(corners_.size());
    for (auto i = 0U; i != order.size(); ++i) {
      order[i] = i;
    }
    std::ranges::stable_sort(order, {}, [&](auto const i) { return ids_[i]; });
    for (auto i = 0U; i != order.size(); ++i) {
      if (i == 0U || ids_[order[i]] != ids_[order[i - 1U]]) {
        node_corner_.push_back(order[i]);
        node_ids_.push_back(ids_[order[i]]);
      }
      corners_[order[i]].node_ = n_nodes() - 1U;
    }
  }

  std::uint32_t n_nodes() const {
    return static_cast<std::uint32_t>(node_ids_.size());
  }

  // Nothing passes a blocked vertex: it is not an entry.
  bool select_entries() {
    node_is_entry_.resize(n_nodes());
    for (auto const& c : corners_) {
      if (c.entry_) {
        node_is_entry_[c.node_] = true;
      }
    }
    for (auto const& c : corners_) {
      if (get_vertex(a_, c.ref_).blocked_) {
        node_is_entry_[c.node_] = false;
      }
    }
    entry_idx_.assign(n_nodes(), kInvalid);
    for (auto i = 0U; i != n_nodes(); ++i) {
      if (node_is_entry_[i]) {
        entry_idx_[i] = static_cast<std::uint32_t>(entries_.size());
        entries_.push_back(i);
        result_.n_interior_entries_ += node_corner_[i] >= n_outline_ ? 1U : 0U;
      }
    }
    result_.n_entries_ = static_cast<std::uint32_t>(entries_.size());
    if (entries_.size() < 2U) {
      return fail(area_routing_status::kNoEntries);
    }
    if (entries_.size() > opt_.max_entries_) {
      return fail(area_routing_status::kTooLarge);
    }
    return true;
  }

  // Corners where paths can start, end or bend.
  bool select_candidates() {
    for (auto i = 0U; i != corners_.size(); ++i) {
      if (corners_[i].reflex_ || node_is_entry_[corners_[i].node_]) {
        candidates_.push_back(i);
      }
    }
    if (candidates_.size() > opt_.max_candidates_) {
      return fail(area_routing_status::kTooLarge);
    }
    return true;
  }

  void init_distance() {
    x_scale_ = kMetersPerUnit *
               std::cos(origin_.as_latlng().lat_ * std::numbers::pi / 180.0);
    y_scale_ = kMetersPerUnit;
  }

  float distance(vec const p, vec const q) const {
    auto const d = q - p;
    return static_cast<float>(std::hypot(static_cast<double>(d.x_) * x_scale_,
                                         static_cast<double>(d.y_) * y_scale_));
  }

  float distance(std::uint32_t const x, std::uint32_t const y) const {
    return distance(corners_[node_corner_[x]].pos_,
                    corners_[node_corner_[y]].pos_);
  }

  // The outline plus all tangent lines of sight between the candidates.
  void build_search_graph() {
    g_.out_.resize(n_nodes());
    for (auto const& c : corners_) {
      auto const& next = corners_[c.next_];
      if (c.node_ != next.node_) {
        g_.add(c.node_, next.node_, distance(c.pos_, next.pos_), true);
      }
    }

    auto side = std::vector<int>(corners_.size());
    for (auto i = 0U; i != candidates_.size(); ++i) {
      auto const& ci = corners_[candidates_[i]];
      auto const i_is_entry = node_is_entry_[ci.node_];
      for (auto j = i + 1U; j != candidates_.size(); ++j) {
        auto const& cj = corners_[candidates_[j]];
        if (ci.node_ == cj.node_ || ci.pos_ == cj.pos_) {
          continue;
        }
        auto const d = cj.pos_ - ci.pos_;
        auto const rd = ci.pos_ - cj.pos_;
        if (!points_inside(corners_, ci, d) ||
            !points_inside(corners_, cj, rd)) {
          continue;
        }
        // Paths end at entries in any direction, but only bend at tangents.
        auto const j_is_entry = node_is_entry_[cj.node_];
        if ((!i_is_entry && !is_tangent(corners_, ci, d)) ||
            (!j_is_entry && !is_tangent(corners_, cj, rd))) {
          continue;
        }
        if (!is_unobstructed(corners_, n_outline_, side, ci.pos_, cj.pos_)) {
          continue;
        }
        g_.add(ci.node_, cj.node_, distance(ci.pos_, cj.pos_), false);
        ++result_.n_visibility_edges_;
      }
    }
  }

  // The result graph h starts with what is part of the routing graph
  // already: the outline between consecutive entries (if ring_routable_) and
  // the links.
  void add_existing_connections() {
    h_.out_.resize(n_nodes());
    if (opt_.ring_routable_) {
      for (auto const& r : ring_ranges_) {
        if (r.n_ >= 2U && r.routable_) {
          add_outline_between_entries(r);
        }
      }
    }

    auto const find_entry = [&](std::uint64_t const id) {
      auto const it = std::ranges::lower_bound(node_ids_, id);
      return it != end(node_ids_) && *it == id
                 ? entry_idx_[static_cast<std::size_t>(it - begin(node_ids_))]
                 : kInvalid;
    };
    for (auto const& l : a_.links_) {
      auto const from = find_entry(l.from_);
      auto const to = find_entry(l.to_);
      if (from != kInvalid && to != kInvalid && from != to) {
        h_.add(entries_[from], entries_[to], static_cast<float>(l.length_),
               true);
      }
    }
  }

  // Walks the ring once, starting at a blocked vertex if there is one:
  // consecutive entries are connected unless a blocked vertex lies between
  // them (a blocked entry is not connected at all).
  void add_outline_between_entries(ring_range const& r) {
    auto const is_blocked = [&](std::uint32_t const i) {
      return get_vertex(a_, corners_[i].ref_).blocked_;
    };
    auto const base = r.base_;
    auto const n = r.n_;
    auto start = base;
    for (auto i = base; i != base + n; ++i) {
      if (is_blocked(i)) {
        start = i;
        break;
      }
    }
    auto const has_block = is_blocked(start);
    auto first = kInvalid, prev = kInvalid;
    auto first_at = 0.0, prev_at = 0.0, length = 0.0;
    for (auto step = 0U; step != n; ++step) {
      auto const i = base + (start - base + step) % n;
      if (is_blocked(i)) {
        prev = kInvalid;
      } else if (auto const e = entry_idx_[corners_[i].node_]; e != kInvalid) {
        if (prev != kInvalid && prev != e) {
          h_.add(entries_[prev], entries_[e],
                 static_cast<float>(length - prev_at), true);
        }
        if (first == kInvalid) {
          first = e;
          first_at = length;
        }
        prev = e;
        prev_at = length;
      }
      auto const next = i + 1U == base + n ? base : i + 1U;
      length +=
          static_cast<double>(distance(corners_[i].pos_, corners_[next].pos_));
    }
    // Closing the ring: from the last entry back to the first one.
    if (!has_block && prev != kInvalid && first != kInvalid && prev != first) {
      h_.add(entries_[prev], entries_[first],
             static_cast<float>(length - prev_at + first_at), true);
    }
  }

  bool is_generated(std::uint32_t const x, std::uint32_t const y) const {
    return std::ranges::any_of(
        h_.out_[x], [&](edge const& e) { return e.to_ == y && !e.existing_; });
  }

  void add_generated(std::uint32_t const x,
                     std::uint32_t const y,
                     float const dist) {
    ++degree_[x];
    ++degree_[y];
    h_.add(x, y, dist, false);
  }

  // kVisibilityGraph: the whole search graph.
  void add_all_search_edges() {
    degree_.resize(n_nodes());
    for (auto x = 0U; x != n_nodes(); ++x) {
      for (auto const& e : g_.out_[x]) {
        if (x < e.to_ && !is_generated(x, e.to_)) {
          add_generated(x, e.to_, e.dist_);
        }
      }
    }
  }

  // Shortest paths from every entry to all others, sorted by length.
  void compute_shortest_paths() {
    auto const k = static_cast<std::uint32_t>(entries_.size());
    trees_.resize(k);
    auto d = dijkstra{};
    for (auto si = 0U; si + 1U < k; ++si) {
      d.run(g_, entries_[si]);
      for (auto ti = si + 1U; ti != k; ++ti) {
        if (d.pred_[entries_[ti]] != kInvalid) {  // else: invalid geometry
          pairs_.push_back({d.dist_[entries_[ti]], si, ti});
        }
      }
      trees_[si] = d.pred_;
    }
    std::ranges::sort(pairs_, [](entry_pair const& x, entry_pair const& y) {
      return std::tie(x.dist_, x.from_, x.to_) <
             std::tie(y.dist_, y.from_, y.to_);
    });
  }

  // Greedy spanner: going through the pairs from short to long, the shortest
  // path of a pair is only added if the paths added so far (and the existing
  // connections) do not already connect it within the allowed stretch. Paths
  // share their segments: where they meet or part at a corner, the corner
  // becomes a junction. This drops all paths that follow the outline, and the
  // parts of paths that are covered by others already.
  //
  // Distances in h only get shorter as segments are added: distances from an
  // entry computed earlier are upper bounds. They are only computed again
  // when the bound is not good enough (Farshi and Gudmundsson).
  void run_spanner() {
    degree_.resize(n_nodes());
    auto upper = std::vector<std::vector<double>>(entries_.size());
    auto in_h = dijkstra{};
    auto path = std::vector<std::uint32_t>{};
    for (auto const& p : pairs_) {
      auto const bound =
          p.dist_ * opt_.max_stretch_ * (1.0 + kRelativeLengthTolerance) +
          kAbsoluteLengthTolerance;
      auto& from = upper[p.from_];
      auto const& to = upper[p.to_];
      if ((!from.empty() && from[entries_[p.to_]] <= bound) ||
          (!to.empty() && to[entries_[p.from_]] <= bound)) {
        continue;
      }
      in_h.run(h_, entries_[p.from_]);
      from = in_h.dist_;
      if (from[entries_[p.to_]] <= bound) {
        continue;
      }

      path.clear();
      for (auto n = entries_[p.to_]; n != kInvalid; n = trees_[p.from_][n]) {
        path.push_back(n);
      }
      if (exceeds_way_limit(path)) {
        ++result_.n_capped_;
        continue;
      }
      for (auto i = 0U; i + 1U < path.size(); ++i) {
        auto const x = path[i], y = path[i + 1U];
        if (!is_generated(x, y)) {
          add_generated(x, y, distance(x, y));
        }
      }
    }
  }

  // Would the new segments of the path exceed max_ways_per_node_?
  bool exceeds_way_limit(std::vector<std::uint32_t> const& path) const {
    for (auto i = 0U; i + 1U < path.size(); ++i) {
      if (!is_generated(path[i], path[i + 1U]) &&
          (degree_[path[i]] + 1U > opt_.max_ways_per_node_ ||
           degree_[path[i + 1U]] + 1U > opt_.max_ways_per_node_)) {
        return true;
      }
    }
    return false;
  }

  // Ways: chains of generated segments between entries and junctions
  // (corners where more than two segments meet).
  void extract_ways() {
    auto const is_end = [&](std::uint32_t const n) {
      return node_is_entry_[n] || degree_[n] != 2U;
    };
    auto done = std::vector<std::pair<std::uint32_t, std::uint32_t>>{};
    auto const is_done = [&](std::uint32_t const x, std::uint32_t const y) {
      return std::ranges::binary_search(
          done, std::pair{std::min(x, y), std::max(x, y)});
    };
    for (auto start = 0U; start != n_nodes(); ++start) {
      if (degree_[start] == 0U || !is_end(start)) {
        continue;
      }
      auto next = std::vector<std::uint32_t>{};
      for (auto const& e : h_.out_[start]) {
        if (!e.existing_) {
          next.push_back(e.to_);
        }
      }
      std::ranges::sort(next);
      for (auto const first : next) {
        if (is_done(start, first)) {
          continue;
        }
        auto& way = result_.ways_.emplace_back();
        way.push_back(corners_[node_corner_[start]].ref_);
        auto prev = start, curr = first;
        auto chain = std::vector<std::pair<std::uint32_t, std::uint32_t>>{};
        while (true) {
          chain.emplace_back(std::min(prev, curr), std::max(prev, curr));
          way.push_back(corners_[node_corner_[curr]].ref_);
          if (is_end(curr)) {
            break;
          }
          for (auto const& e : h_.out_[curr]) {
            if (!e.existing_ && e.to_ != prev) {
              prev = curr;
              curr = e.to_;
              break;
            }
          }
        }
        result_.end_ids_.emplace_back(node_ids_[start], node_ids_[curr]);
        for (auto const& c : chain) {
          utl::insert_sorted(done, c);
        }
      }
    }
    for (auto n = 0U; n != n_nodes(); ++n) {
      if (degree_[n] != 0U && !node_is_entry_[n] && degree_[n] != 2U) {
        result_.junctions_.push_back(node_ids_[n]);
      }
    }
  }

  area const& a_;
  area_routing_options const& opt_;
  area_routing_result result_;

  point origin_{};
  std::vector<corner> corners_;
  std::vector<std::uint64_t> ids_;  // vertex id (search key) per corner
  std::vector<std::uint64_t> line_ids_;  // vertex ids of the line corners
  std::vector<ring_range> ring_ranges_;
  std::uint32_t n_outline_{0U};  // corners before the interior points

  // Per search graph node: representative corner, vertex id (ascending),
  // entry or not, index into entries_.
  std::vector<std::uint32_t> node_corner_;
  std::vector<std::uint64_t> node_ids_;
  std::vector<bool> node_is_entry_;
  std::vector<std::uint32_t> entry_idx_;

  std::vector<std::uint32_t> entries_;  // nodes
  std::vector<std::uint32_t> candidates_;  // corners

  double x_scale_{0.0}, y_scale_{0.0};  // meters per unit

  search_graph g_;  // search graph: outline + lines of sight
  search_graph h_;  // result: existing connections + generated segments
  std::vector<std::uint32_t> degree_;  // generated segments per node

  std::vector<entry_pair> pairs_;
  std::vector<std::vector<std::uint32_t>> trees_;  // predecessors per entry
};

}  // namespace

area_routing_result compute_area_ways(area const& a,
                                      area_routing_options const& opt) {
  return area_router{a, opt}.run();
}

}  // namespace osr
