#pragma once

#include "rtree.h"

#include "geo/box.h"
#include "geo/fixed_latlng.h"

#include "utl/visit.h"
#include "utl/zip.h"

#include "osr/types.h"
#include "osr/ways.h"
#include "utl/parser/cstr.h"

namespace osr {

using ref_t = std::variant<way_idx_t, node_idx_t>;
using ref_value_t = std::uint32_t;

static_assert(sizeof(ref_value_t) >= sizeof(way_idx_t) &&
              sizeof(ref_value_t) >= sizeof(node_idx_t));

constexpr auto const kNodeMarker =
    ref_value_t{1U << (sizeof(ref_value_t) * 8U - 1U)};

constexpr bool is_way(ref_value_t const v) { return v < kNodeMarker; }

constexpr ref_t to_ref(ref_value_t const v) {
  if (is_way(v)) {
    return way_idx_t{v};
  } else {
    return node_idx_t{v - kNodeMarker};
  }
}

constexpr ref_value_t to_value(ref_t const r) {
  return utl::visit(
      r,  //
      [](way_idx_t x) { return to_idx(x); },
      [](node_idx_t x) { return to_idx(x) + kNodeMarker; });
}

struct platforms {
  platforms(std::filesystem::path p, cista::mmap::protection const mode)
      : p_{std::move(p)},
        mode_{mode},
        node_pos_{mm("node_pos.bin")},
        platform_ref_{cista::paged<mm_vec32<ref_value_t>>{
                          mm_vec32<ref_value_t>{mm("platform_ref_data.bin")}},
                      mm_vec<cista::page<std::uint32_t, std::uint16_t>>{
                          mm("platform_ref_index.bin")}},
        platform_names_{{mm_vec<std::uint64_t>{mm("platform_names_idx_0.bin")},
                         mm_vec<std::uint64_t>{mm("platform_names_idx_1.bin")}},
                        mm_vec<char>{mm("platform_names_data.bin")}} {}

  ~platforms() {
    if (rtree_ != nullptr) {
      rtree_free(rtree_);
    }
  }

  platform_idx_t way(way_idx_t const w, auto&& tag_range) {
    assert(w != way_idx_t::invalid());
    assert(to_idx(w) < kNodeMarker);
    auto const p = add_names(tag_range);
    if (p == platform_idx_t::invalid()) {
      return platform_idx_t::invalid();
    }
    platform_ref_.emplace_back(std::initializer_list<ref_value_t>{to_value(w)});
    return p;
  }

  platform_idx_t node(node_idx_t const n,
                      geo::fixed_latlng const pos,
                      auto&& tag_range) {
    assert(n != node_idx_t::invalid());
    assert(to_idx(n) < kNodeMarker);
    auto const p = add_names(tag_range);

    if (p == platform_idx_t::invalid()) {
      return platform_idx_t::invalid();
    }

    node_pos_.emplace_back(n, point::from_location(pos));
    platform_ref_.emplace_back(std::initializer_list<ref_value_t>{to_value(n)});
    return p;
  }

  platform_idx_t relation(auto&& tag_range) {
    auto const p = add_names(tag_range);

    if (p == platform_idx_t::invalid()) {
      return platform_idx_t::invalid();
    }

    platform_ref_.emplace_back_empty();
    return p;
  }

  platform_idx_t add_names(auto&& tag_range) {
    strings_.clear();
    for (auto const& [key, value] : tag_range) {
      switch (cista::hash(std::string_view{key})) {
        case cista::hash("ref"):
        case cista::hash("ref:IFOPT"):
        case cista::hash("ref:operator"):
        case cista::hash("ref_name"):
        case cista::hash("local_ref"):
        case cista::hash("name"):
        case cista::hash("alt_name"): [[fallthrough]];
        case cista::hash("description"):
          utl::for_each_token(std::string_view{value}, ';', [&](auto const s) {
            strings_.emplace_back(s.view());
          });
      }
    }

    if (strings_.empty()) {
      return platform_idx_t::invalid();
    }

    auto const idx = platform_idx_t{platform_names_.size()};
    platform_names_.emplace_back(strings_);
    return idx;
  }

  level_t get_level(ways const& w, platform_idx_t const i) const {
    if (i == platform_idx_t::invalid()) {
      return level_t{0.0F};
    }
    auto const& plref = platform_ref_.at(i);
    return utl::visit(
        to_ref(plref.at(0)),
        [&](way_idx_t x) { return w.r_->way_properties_[x].from_level(); },
        [&](node_idx_t x) { return w.r_->node_properties_[x].from_level(); });
  }

  template <typename Fn>
  void find(geo::latlng const& x, Fn&& fn) const {
    find({x.lat() - 0.01, x.lng() - 0.01}, {x.lat() + 0.01, x.lng() + 0.01},
         std::forward<Fn>(fn));
  }

  template <typename Fn>
  void find(geo::latlng const& a, geo::latlng const& b, Fn&& fn) const {
    auto const min =
        std::array{std::min(a.lng_, b.lng_), std::min(a.lat_, b.lat_)};
    auto const max =
        std::array{std::max(a.lng_, b.lng_), std::max(a.lat_, b.lat_)};
    rtree_search(
        rtree_, min.data(), max.data(),
        [](double const* /* min */, double const* /* max */, void const* item,
           void* udata) {
          (*reinterpret_cast<Fn*>(udata))(
              platform_idx_t{static_cast<way_idx_t::value_t>(
                  reinterpret_cast<std::size_t>(item))});
          return true;
        },
        &fn);
  }

  point get_node_pos(node_idx_t const i) const {
    auto const it =
        std::lower_bound(begin(node_pos_), end(node_pos_), i,
                         [](auto&& a, auto&& b) { return a.first < b; });
    utl::verify(it != end(node_pos_) || it->first == i, "node pos not found");
    return it->second;
  }

  void build_rtree(ways const& w) {
    assert(rtree_ == nullptr);

    rtree_ = rtree_new();

    auto i = platform_idx_t{0U};
    if (platform_ref_.empty()) {
      return;
    }
    for (auto const refs : platform_ref_) {
      for (auto const ref : refs) {
        assert(ref != std::numeric_limits<decltype(ref)>::max());
        utl::visit(
            to_ref(ref),
            [&](node_idx_t const x) {
              auto const pos = get_node_pos(x).as_latlng();
              auto const min_corner = std::array{pos.lng(), pos.lat()};
              rtree_insert(
                  rtree_, min_corner.data(), nullptr,
                  reinterpret_cast<void*>(static_cast<std::size_t>(to_idx(i))));
            },

            [&](way_idx_t const x) {
              auto b = geo::box{};
              for (auto const& c : w.way_polylines_[x]) {
                auto const l =
                    geo::fixed_latlng{.lat_ = c.lng_, .lng_ = c.lat_};
                if (l.valid()) {
                  b.extend(geo::latlng{l.lat(), l.lng()});
                }
              }

              auto const min_corner = b.min_.lnglat();
              auto const max_corner = b.max_.lnglat();

              rtree_insert(
                  rtree_, min_corner.data(), max_corner.data(),
                  reinterpret_cast<void*>(static_cast<std::size_t>(to_idx(i))));
            });
      }
      ++i;
    }
  }

  cista::mmap mm(char const* file) {
    return cista::mmap{(p_ / file).generic_string().c_str(), mode_};
  }

  std::filesystem::path p_;
  cista::mmap::protection mode_;
  mm_vec<pair<node_idx_t, point>> node_pos_;
  mm_paged_vecvec<platform_idx_t, ref_value_t> platform_ref_;
  mm_nvec<platform_idx_t, char, 2> platform_names_;

  vecvec<std::uint32_t, char> strings_;

  rtree* rtree_{nullptr};
};

}  // namespace osr